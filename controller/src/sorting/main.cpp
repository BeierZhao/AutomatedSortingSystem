// Automated Sorting System build: the full firmware. It drives every GPIO
// peripheral of the board (four arm servos, gripper servo, conveyor stepper,
// part sensor, ultrasonic obstacle sensor, joystick) and serves every
// controller interface 4.1 to 4.8 plus /controller/start. The arm4dof build
// is a subset of it.
//
// State machine (STOP / IDLE / AUTO / MANUAL) and sequence control:
// controller/README.md, "State machine" and "Sequence control". Engineering
// parameters are set on the serial HMI only (EngParams.h); the HTTP side
// only sends run-time commands (start, permit, jogs, position config).
#include <Arduino.h>

#include "AppNet.h"
#include "ArmDriver.h"
#include "ArmMachine.h"
#include "BoardPins.h"
#include "ControllerApi.h"
#include "Conveyor.h"
#include "EngParams.h"
#include "Gripper.h"
#include "HmiCommands.h"
#include "NetApply.h"
#include "Joystick.h"
#include "ObstacleMonitor.h"
#include "PartSensor.h"
#include "PositionConfig.h"
#include "SafetyIoConfig.h"
#include "ScadaClient.h"
#include "Sequencer.h"
#include "SerialConsole.h"
#include "SortingConfig.h"
#include "ToolHead.h"

using namespace arm;

static ArmDriver driver;
static ArmMachine machine(driver);
static SerialConsole console(driver, machine);
static ControllerApi api(machine, NET_CONTROLLER_HTTP_PORT);
static ScadaClient scada;
static Conveyor conveyor;
static PositionConfig positions;
static PartSensor partSensor;
static Gripper gripper;
static ObstacleMonitor obstacle;
static Joystick joystick(machine);
static Sequencer sequencer;

// Runs in the obstacle task when the alarm is raised or cleared. Raised:
// freeze, permit = 0, STOP (in MANUAL nothing happens: manual mode skips
// every interlock). The permit guard keeps STOP while it is active.
static void onObstacleAlarm(bool active) {
    machine.setTcpBlocked(active);
    scada.reportAlarm(safety::kObstacleAlarmMessage, active);
    if (active) machine.obstacleStop();
}

static bool idleOrStop() {
    const MachineMode m = machine.mode();
    return m == MachineMode::kIdle || m == MachineMode::kStop;
}

// ---------------- HTTP ----------------

// 4.4 move conveyor: {"direction": bool, "distance": int mm}
static void handleMoveConveyor(AsyncWebServerRequest *request, JsonObjectConst body) {
    if (!body["direction"].is<bool>() || !body["distance"].is<int32_t>()) {
        ControllerApi::sendError(request, 400, "direction (boolean), distance (integer) required");
        return;
    }
    const bool direction = body["direction"];
    const int32_t distance = body["distance"];
    // Assumption: a negative or huge distance is a malformed request, since
    // the specification has no "invalid" result for this interface.
    if (distance < 0 || distance > sorting::kConveyorMaxDistanceMm) {
        ControllerApi::sendError(request, 400, "distance must be 0 to 470 mm");
        return;
    }
    api.deferOperationResult(request, "move-conveyor", [direction, distance](ArmMachine::DoneFn done) {
        return machine.startAux([&]() {
            return conveyor.start(direction, (uint32_t)distance, [done](bool completed) {
                done(completed ? OpResult::kSuccess : OpResult::kRejected);
            });
        });
    });
}

// 4.1 update position config: answers {"operation_done": bool}. IDLE only.
static void handleUpdatePositionConfig(AsyncWebServerRequest *request, JsonObjectConst body) {
    String error;
    bool done = false;
    if (machine.mode() != MachineMode::kIdle) {
        error = "only accepted in IDLE";
    } else {
        done = positions.update(body, error);
    }
    if (done) {
        Serial.printf("[%lu] Position config saved\n", millis());
    } else {
        Serial.printf("[%lu] Position config refused: %s\n", millis(), error.c_str());
    }
    JsonDocument doc;
    doc["operation_done"] = done;
    ControllerApi::sendJson(request, 200, doc);
}

// 4.9 start: {"start": bool}, answers {} like set-running-permit. true in
// IDLE starts AUTO; anything else is ignored.
static void handleStart(AsyncWebServerRequest *request, JsonObjectConst body) {
    if (!body["start"].is<bool>()) {
        ControllerApi::sendError(request, 400, "start (boolean) required");
        return;
    }
    if (body["start"].as<bool>()) {
        const bool started = sequencer.start();
        Serial.printf("[%lu] start: %s\n", millis(),
                      started ? "AUTO" : "ignored (not in IDLE)");
    }
    JsonDocument doc;
    doc.to<JsonObject>();
    ControllerApi::sendJson(request, 200, doc);
}

// ---------------- Serial commands ----------------

// GRIP OPEN | CLOSE | OFF | <servo angle>: commissioning of the gripper,
// IDLE only (STOP keeps the gripper as it is). Answers "#GR:".
static void handleGripCommand(const char *args, Stream &io) {
    if (machine.mode() != MachineMode::kIdle) {
        io.printf("#GR:ERR only in IDLE (now %s)\n", machineModeText(machine.mode()));
        return;
    }
    while (*args == ' ') args++;
    if (strcasecmp(args, "OPEN") == 0) {
        gripper.open();
    } else if (strcasecmp(args, "CLOSE") == 0) {
        gripper.close();
    } else if (strcasecmp(args, "OFF") == 0) {
        gripper.release();
        io.println(F("#GR:OK off (servo limp)"));
        return;
    } else {
        char *end = nullptr;
        const float deg = strtof(args, &end);
        if (end == args) {
            io.println(F("#GR:ERR usage: GRIP OPEN|CLOSE|OFF|<angle>"));
            return;
        }
        const float t = gripper.setAngle(deg);
        if (fabsf(t - deg) > 0.05f) {
            io.printf("#GR:OK %.1f (clamped to %.0f..%.0f)\n", t, sorting::kGripperMinDeg,
                      sorting::kGripperMaxDeg);
            return;
        }
    }
    io.printf("#GR:OK %.1f\n", gripper.target());
}

// CV F|B <mm>: jog the belt forward / backward, same rules as 4.4 move
// conveyor (IDLE only, nothing else running). CV STOP: stop the belt only.
static void handleConveyorCommand(const char *args, Stream &io) {
    while (*args == ' ') args++;
    if (strcasecmp(args, "STOP") == 0) {
        conveyor.stop();
        io.println(F("#CV:OK stopped"));
        return;
    }
    const char dir = toupper((unsigned char)*args);
    char *end = nullptr;
    const long mm = (dir == 'F' || dir == 'B') ? strtol(args + 1, &end, 10) : 0;
    if ((dir != 'F' && dir != 'B') || end == args + 1 || mm < 1 ||
        mm > sorting::kConveyorMaxDistanceMm) {
        io.printf("#CV:ERR usage: CV F|B <1-%ld mm> or CV STOP\n",
                  (long)sorting::kConveyorMaxDistanceMm);
        return;
    }
    const bool forward = dir == 'F';
    const OpResult r = machine.startAux([&]() {
        return conveyor.start(forward, (uint32_t)mm, [](bool completed) {
            Serial.println(completed ? F("#CV:DONE") : F("#CV:DONE aborted"));
        });
    });
    if (r == OpResult::kPending) {
        io.printf("#CV:OK %s %ld mm\n", forward ? "forward" : "backward", mm);
    } else {
        io.printf("#CV:ERR rejected, needs IDLE and no command running (now %s)\n",
                  machineModeText(machine.mode()));
    }
}

// Splits `args` into up to `max` numbers. Returns how many were read.
static int parseFloats(const char *args, float *out, int max) {
    int n = 0;
    const char *p = args;
    while (n < max) {
        char *end = nullptr;
        const float v = strtof(p, &end);
        if (end == p) break;
        out[n++] = v;
        p = end;
    }
    while (*p == ' ') p++;
    return *p == '\0' ? n : -1;  // trailing text: malformed
}

static const uint32_t kBauds[] = {9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};

// PRM <key> <values>: engineering parameters (EngParams.h). IDLE or STOP
// only. Answers "#PRM:OK ..." / "#PRM:ERR ...".
static void handlePrmCommand(char *args, Stream &io) {
    while (*args == ' ') args++;
    char *value = strchr(args, ' ');
    if (value) {
        *value++ = '\0';
        while (*value == ' ') value++;
    } else {
        value = args + strlen(args);
    }
    const char *key = args;
    if (!idleOrStop()) {
        io.printf("#PRM:ERR only in IDLE or STOP (now %s)\n", machineModeText(machine.mode()));
        return;
    }
    float v[4];
    if (strcasecmp(key, "GRIP") == 0) {
        if (parseFloats(value, v, 2) != 2) {
            io.println(F("#PRM:ERR usage: PRM GRIP <open angle> <closed angle>"));
            return;
        }
        if (v[0] < sorting::kGripperMinDeg || v[0] > sorting::kGripperMaxDeg ||
            v[1] < sorting::kGripperMinDeg || v[1] > sorting::kGripperMaxDeg) {
            io.printf("#PRM:ERR angles must be %.0f to %.0f\n", sorting::kGripperMinDeg,
                      sorting::kGripperMaxDeg);
            return;
        }
        if (fabsf(v[0] - v[1]) < 5.0f) {
            io.println(F("#PRM:ERR open and closed must differ by 5 degrees or more"));
            return;
        }
        gripper.setOpenClosed(v[0], v[1]);
        eng::storeGripper(v[0], v[1]);
        io.printf("#PRM:OK GRIP open %.1f closed %.1f\n", v[0], v[1]);
    } else if (strcasecmp(key, "LIMIT") == 0) {
        if (parseFloats(value, v, 3) != 3 || v[0] < 1 || v[0] > kJointCount ||
            v[0] != (int)v[0]) {
            io.println(F("#PRM:ERR usage: PRM LIMIT <joint 1-4> <min> <max>"));
            return;
        }
        const int j = (int)v[0] - 1;
        const char *err = machine.setJointLimits(j, v[1], v[2]);
        if (err) {
            io.printf("#PRM:ERR %s\n", err);
            return;
        }
        eng::storeLimits(j, v[1], v[2]);
        io.printf("#PRM:OK LIMIT %d %.1f %.1f\n", j + 1, v[1], v[2]);
    } else if (strcasecmp(key, "HOME") == 0) {
        JointAngles home;
        if (strcasecmp(value, "HERE") == 0) {
            home = machine.currentJoints();
        } else if (parseFloats(value, v, 4) == 4) {
            for (int j = 0; j < kJointCount; j++) home.q[j] = v[j];
        } else {
            io.println(F("#PRM:ERR usage: PRM HOME <q1> <q2> <q3> <q4> | PRM HOME HERE"));
            return;
        }
        const char *err = machine.setHome(home);
        if (err) {
            io.printf("#PRM:ERR %s\n", err);
            return;
        }
        eng::storeHome(home);
        io.printf("#PRM:OK HOME %.1f %.1f %.1f %.1f\n", home.q[0], home.q[1], home.q[2],
                  home.q[3]);
    } else if (strcasecmp(key, "APPROACH") == 0) {
        if (parseFloats(value, v, 1) != 1 || v[0] < 5.0f || v[0] > 200.0f) {
            io.println(F("#PRM:ERR usage: PRM APPROACH <mm 5-200>"));
            return;
        }
        eng::storeApproach(v[0]);
        io.printf("#PRM:OK APPROACH %.1f\n", v[0]);
    } else if (strcasecmp(key, "FEED") == 0) {
        if (parseFloats(value, v, 1) != 1 || v[0] < 10.0f || v[0] > 10000.0f) {
            io.println(F("#PRM:ERR usage: PRM FEED <mm 10-10000>"));
            return;
        }
        eng::storeFeedMax((int32_t)v[0]);
        io.printf("#PRM:OK FEED %ld\n", (long)v[0]);
    } else if (strcasecmp(key, "VHOST") == 0) {
        const size_t len = strlen(value);
        if (len < 1 || len > 63 || strchr(value, ' ')) {
            io.println(F("#PRM:ERR usage: PRM VHOST <host or IP, 1-63 characters>"));
            return;
        }
        eng::storeVisionHost(value);
        io.printf("#PRM:OK VHOST %s\n", value);
    } else if (strcasecmp(key, "VPORT") == 0) {
        const long port = atol(value);
        if (port < 1 || port > 65535) {
            io.println(F("#PRM:ERR usage: PRM VPORT <1-65535>"));
            return;
        }
        eng::storeVisionPort((uint16_t)port);
        io.printf("#PRM:OK VPORT %ld\n", port);
    } else if (strcasecmp(key, "VPATH") == 0) {
        const size_t len = strlen(value);
        bool ok = value[0] == '/' && len <= 100;
        for (const char *c = value; ok && *c; c++) ok = *c > ' ' && *c <= '~';
        if (!ok) {
            io.println(F("#PRM:ERR usage: PRM VPATH </path>, no spaces, at most 100 characters"));
            return;
        }
        eng::storeVisionPath(value);
        io.printf("#PRM:OK VPATH %s\n", value);
    } else if (strcasecmp(key, "VTIMEOUT") == 0) {
        const long ms = atol(value);
        if (ms < 1000 || ms > 60000) {
            io.println(F("#PRM:ERR usage: PRM VTIMEOUT <ms 1000-60000>"));
            return;
        }
        eng::storeVisionTimeout((uint32_t)ms);
        io.printf("#PRM:OK VTIMEOUT %ld\n", ms);
    } else if (strcasecmp(key, "BAUD") == 0) {
        const long baud = atol(value);
        bool ok = false;
        for (uint32_t b : kBauds) ok = ok || (long)b == baud;
        if (!ok) {
            io.println(F("#PRM:ERR usage: PRM BAUD <9600|19200|38400|57600|115200|230400|460800|921600>"));
            return;
        }
        eng::storeBaud((uint32_t)baud);
        io.printf("#PRM:OK BAUD %ld stored, REBOOT to apply (reconnect at %ld)\n", baud, baud);
    } else if (strcasecmp(key, "DEFAULT") == 0) {
        eng::clear();
        ArmConfig d = defaultArmConfig();
        d.tool = gripperTool();
        eng::load(d);
        const EngParams e = eng::current();
        gripper.setOpenClosed(e.gripOpenDeg, e.gripClosedDeg);
        const char *err = machine.setArmParams(e.limMin, e.limMax, e.home);
        if (err) {
            io.printf("#PRM:ERR defaults stored, but arm limits / home not applied: %s\n", err);
            return;
        }
        const bool baudPending = e.baud != eng::activeBaud();
        io.printf("#PRM:OK engineering parameters back to defaults and applied%s\n",
                  baudPending ? " (baud rate after REBOOT)" : "");
    } else {
        io.println(F("#PRM:ERR keys: GRIP, LIMIT, HOME, APPROACH, FEED, VHOST, VPORT, VPATH, "
                     "VTIMEOUT, BAUD, DEFAULT"));
    }
}

// SRTEST: queues one sorting result report with fixed example values, to
// check the receiver and the stored SRPATH.
static void sendTestResult(Stream &io) {
    SortingResult r;
    r.readingResult = "success";
    r.origin = "Hamilton";
    r.destination = "Toronto";
    r.partId = "10234";
    r.repository = "Repo3";
    r.sortingResult = true;
    scada.reportSortingResult(r);
    io.printf("#SR:OK test sorting result queued for %s\n",
              settings::active().scadaResultPath.c_str());
}

static bool handleSortingCommand(char *line, Stream &io) {
    if (strncasecmp(line, "GRIP", 4) == 0 && (line[4] == ' ' || line[4] == '\0')) {
        handleGripCommand(line + 4, io);
        return true;
    }
    if (strncasecmp(line, "PRM", 3) == 0 && (line[3] == ' ' || line[3] == '\0')) {
        handlePrmCommand(line + 3, io);
        return true;
    }
    if (strncasecmp(line, "CV", 2) == 0 && (line[2] == ' ' || line[2] == '\0')) {
        handleConveyorCommand(line + 2, io);
        return true;
    }
    if (strcasecmp(line, "START") == 0) {
        if (sequencer.start()) {
            io.println(F("#ST:OK AUTO started"));
        } else {
            io.printf("#ST:ERR ignored, needs IDLE (now %s)\n", machineModeText(machine.mode()));
        }
        return true;
    }
    if (strcasecmp(line, "SRTEST") == 0) {
        sendTestResult(io);
        return true;
    }
    return false;
}

// ---------------- INFO ----------------

static void addInfo(JsonObject info) {
    info["conveyor_moving"] = conveyor.busy();
    info["part_present"] = partSensor.present();
    positions.summary(info["position_config"].to<JsonObject>());
    info["distance"] = obstacle.distanceMm();
    info["alarm"] = obstacle.alarmActive();
    const Joystick::Reading r = joystick.reading();
    JsonObject js = info["joystick"].to<JsonObject>();
    js["raw_x"] = r.rawX;
    js["raw_y"] = r.rawY;
    js["centre_x"] = r.centreX;
    js["centre_y"] = r.centreY;
    js["x"] = round(r.x * 100.0) / 100.0;
    js["y"] = round(r.y * 100.0) / 100.0;
    js["sw"] = r.pressed;

    const EngParams e = eng::current();
    JsonObject g = info["gripper"].to<JsonObject>();
    g["state"] = gripper.state();
    g["angle"] = round(gripper.angle() * 10.0) / 10.0;
    g["target"] = round(gripper.target() * 10.0) / 10.0;
    g["open"] = e.gripOpenDeg;
    g["closed"] = e.gripClosedDeg;
    g["min"] = sorting::kGripperMinDeg;
    g["max"] = sorting::kGripperMaxDeg;
    g["attached"] = gripper.attached();
    g["tcp_z"] = machine.config().tool.zOffset;

    sequencer.info(info["sequence"].to<JsonObject>());

    JsonObject p = info["params"].to<JsonObject>();
    p["grip_open"] = e.gripOpenDeg;
    p["grip_closed"] = e.gripClosedDeg;
    JsonArray lim = p["limits"].to<JsonArray>();
    JsonArray home = p["home"].to<JsonArray>();
    for (int j = 0; j < kJointCount; j++) {
        JsonArray l = lim.add<JsonArray>();
        l.add(e.limMin[j]);
        l.add(e.limMax[j]);
        home.add(round(e.home.q[j] * 10.0) / 10.0);
    }
    p["approach"] = e.approachMm;
    p["feed_max"] = e.feedMaxMm;
    p["vhost"] = e.visionHost;
    p["vport"] = e.visionPort;
    p["vpath"] = e.visionPath;
    p["vtimeout"] = e.visionTimeoutMs;
    p["baud"] = e.baud;
    p["baud_active"] = eng::activeBaud();
}

// ---------------- Setup ----------------

// Applies the stored limits and home pose to the boot config. A stored value
// that no longer fits the servo mapping is skipped (default kept).
static void applyStoredArmParams(ArmConfig &cfg, const EngParams &e) {
    for (int j = 0; j < kJointCount; j++) {
        if (!(e.limMin[j] < e.limMax[j])) continue;
        const float s1 = physToServo(cfg, j, e.limMin[j]);
        const float s2 = physToServo(cfg, j, e.limMax[j]);
        const float lo = fminf(s1, s2), hi = fmaxf(s1, s2);
        if (lo < 0.0f || hi > 180.0f) continue;
        cfg.joint[j].physMin = e.limMin[j];
        cfg.joint[j].physMax = e.limMax[j];
        cfg.joint[j].servoMin = lo;
        cfg.joint[j].servoMax = hi;
    }
    if (checkJoints(cfg, e.home) == kIkOk) cfg.home = e.home;
}

void setup() {
    ArmConfig cfg = defaultArmConfig();
    cfg.tool = gripperTool();
    eng::load(cfg);
    const EngParams e = eng::current();

    Serial.begin(eng::activeBaud());
    settings::load();
    positions.begin();
    applyStoredArmParams(cfg, e);

    ArmHardware hw;
    hw.pin[kBase] = pins::kServoBase;
    hw.pin[kShoulder] = pins::kServoShoulder;
    hw.pin[kElbow] = pins::kServoElbow;
    hw.pin[kWrist] = pins::kServoWrist;

    driver.begin(cfg, hw);
    conveyor.begin(pins::kConveyorCoil, sorting::kConveyorStepsPerMm,
                   sorting::kConveyorStepIntervalUs, sorting::kConveyorForwardReversed);
    partSensor.begin(pins::kPartSensor, sorting::kPartSensorDebounceMs);

    Gripper::Config grip;
    grip.pin = pins::kGripperServo;
    grip.ledcChannel = sorting::kGripperLedcChannel;
    grip.openDeg = e.gripOpenDeg;
    grip.closedDeg = e.gripClosedDeg;
    grip.minDeg = sorting::kGripperMinDeg;
    grip.maxDeg = sorting::kGripperMaxDeg;
    grip.speedDegPerS = sorting::kGripperSpeedDegPerS;
    grip.settleMs = sorting::kGripperSettleMs;
    grip.pulseMinUs = hw.pulseMinUs;
    grip.pulseMaxUs = hw.pulseMaxUs;
    gripper.begin(grip);

    MachineOptions opts;
    opts.wristFollowsTravel = true;       // the sensor faces where the arm goes
    opts.manualIgnoresInterlocks = true;  // MANUAL: the operator's eyes only
    opts.consoleJogOnlyInIdle = true;     // STOP: nothing moves
    machine.begin(cfg, opts);
    machine.attachAux(&conveyor);

    wifiBegin(appNetworkConfig());
    const DeviceSettings net = settings::active();
    scada.begin(net.scadaHost.c_str(), net.scadaPort, net.scadaStatusPath.c_str(),
                net.scadaAlarmPath.c_str(), net.scadaResultPath.c_str());
    netapply::begin(scada);  // SET ... applies at once

    Sequencer::Deps deps;
    deps.machine = &machine;
    deps.conveyor = &conveyor;
    deps.gripper = &gripper;
    deps.sensor = &partSensor;
    deps.positions = &positions;
    deps.scada = &scada;
    sequencer.begin(deps);

    // permit = 1: latched alarms are cleared; an active obstacle alarm keeps
    // STOP. Then the recovery opens the gripper and moves home -> IDLE.
    machine.setPermitGuard([]() {
        sequencer.clearLatchedAlarms();
        if (obstacle.alarmActive()) {
            Serial.printf("[%lu] permit refused: obstacle alarm active\n", millis());
            return false;
        }
        return true;
    });
    machine.onRecover([]() { sequencer.requestRecovery(); });
    machine.onStatus([](const char *status) { scada.reportStatus(status); });
    scada.reportStatus(machine.status());  // "stop" after boot

    console.begin(Serial);
    hmi::begin(console, driver, machine, "sorting", addInfo, handleSortingCommand);
    hmi::setConfigGuard([]() -> const char * {
        return idleOrStop() ? nullptr : "only in IDLE or STOP";
    });

    api.addEndpoint("/controller/move-conveyor", handleMoveConveyor);
    api.addEndpoint("/controller/update-position-config", handleUpdatePositionConfig);
    api.addEndpoint("/controller/start", handleStart);
    // 4.8 get obstacle distance
    api.addReadEndpoint("/controller/get-obstacle-distance",
                        [](JsonObject out) { out["distance"] = obstacle.distanceMm(); });
    api.begin();

    obstacle.begin(pins::kUltrasonicTrig, pins::kUltrasonicEcho, onObstacleAlarm);
    joystick.begin(pins::kJoystickVrx, pins::kJoystickVry, pins::kJoystickSw);
    // Short click in MANUAL: gripper open <-> closed.
    joystick.onClick([]() {
        if (fabsf(gripper.target() - eng::current().gripClosedDeg) < 0.5f) {
            gripper.open();
        } else {
            gripper.close();
        }
    });

    delay(500);
    Serial.println(F("\n=== Arm controller: sorting build ==="));
    console.printWorkspace();
    console.printStatus();
    console.printHelp();
    Serial.println(F("START           : IDLE -> AUTO (same as /controller/start)"));
    Serial.println(F("GRIP OPEN|CLOSE : Open / close the gripper (IDLE only)"));
    Serial.println(F("GRIP <angle>    : Gripper servo angle 90 ~ 180, GRIP OFF = servo limp"));
    Serial.println(F("CV F|B <mm>     : Jog the conveyor forward / backward (IDLE only)"));
    Serial.println(F("CV STOP         : Stop the conveyor"));
    Serial.println(F("PRM <key> ...   : Engineering parameters (IDLE or STOP), PRM alone = keys"));
    Serial.println(F("SRTEST          : Send a test sorting result report (2.3)"));
}

void loop() {
    console.poll();
    delay(2);
}
