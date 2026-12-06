// Arm controller firmware: four arm servos, gripper servo, ultrasonic
// obstacle sensor and joystick. Serves the arm HTTP interface (4.2, 4.3,
// 4.5 to 4.8) and pushes the status / alarm reports (2.1, 2.2).
//
// State machine (STOP / IDLE / MANUAL): controller/README.md, "State
// machine". Engineering parameters are set on the serial HMI only
// (EngParams.h); the HTTP side only sends run-time commands (permit, moves).
#include <Arduino.h>

#include "AppNet.h"
#include "ArmDriver.h"
#include "ArmMachine.h"
#include "BoardPins.h"
#include "CloudReporter.h"
#include "ControllerApi.h"
#include "EngParams.h"
#include "Gripper.h"
#include "HmiCommands.h"
#include "NetApply.h"
#include "Joystick.h"
#include "ObstacleMonitor.h"
#include "Recovery.h"
#include "SafetyIoConfig.h"
#include "ScadaClient.h"
#include "SerialConsole.h"
#include "AppConfig.h"
#include "ToolHead.h"

using namespace arm;

static ArmDriver driver;
static ArmMachine machine(driver);
static SerialConsole console(driver, machine);
static ControllerApi api(machine, NET_CONTROLLER_HTTP_PORT);
static ScadaClient scada;
static Gripper gripper;
static ObstacleMonitor obstacle;
static Joystick joystick(machine);
static Recovery recovery;
static CloudReporter cloud;

// Runs in the obstacle task when the alarm is raised or cleared. Raised:
// freeze, permit = 0, STOP. In MANUAL the arm freezes and stays in MANUAL;
// the joystick cannot move the TCP until the alarm clears. The permit guard
// keeps STOP while it is active.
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
            io.printf("#GR:OK %.1f (clamped to %.0f..%.0f)\n", t, app::kGripperMinDeg,
                      app::kGripperMaxDeg);
            return;
        }
    }
    io.printf("#GR:OK %.1f\n", gripper.target());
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
        if (v[0] < app::kGripperMinDeg || v[0] > app::kGripperMaxDeg ||
            v[1] < app::kGripperMinDeg || v[1] > app::kGripperMaxDeg) {
            io.printf("#PRM:ERR angles must be %.0f to %.0f\n", app::kGripperMinDeg,
                      app::kGripperMaxDeg);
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
        io.println(F("#PRM:ERR keys: GRIP, LIMIT, HOME, BAUD, DEFAULT"));
    }
}

static bool handleAppCommand(char *line, Stream &io) {
    if (strncasecmp(line, "GRIP", 4) == 0 && (line[4] == ' ' || line[4] == '\0')) {
        handleGripCommand(line + 4, io);
        return true;
    }
    if (strncasecmp(line, "PRM", 3) == 0 && (line[3] == ' ' || line[3] == '\0')) {
        handlePrmCommand(line + 3, io);
        return true;
    }
    return false;
}

// ---------------- INFO ----------------

static void addInfo(JsonObject info) {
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
    g["min"] = app::kGripperMinDeg;
    g["max"] = app::kGripperMaxDeg;
    g["attached"] = gripper.attached();
    g["tcp_z"] = machine.config().tool.zOffset;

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
    applyStoredArmParams(cfg, e);

    ArmHardware hw;
    hw.pin[kBase] = pins::kServoBase;
    hw.pin[kShoulder] = pins::kServoShoulder;
    hw.pin[kElbow] = pins::kServoElbow;
    hw.pin[kWrist] = pins::kServoWrist;

    driver.begin(cfg, hw);

    Gripper::Config grip;
    grip.pin = pins::kGripperServo;
    grip.ledcChannel = app::kGripperLedcChannel;
    grip.openDeg = e.gripOpenDeg;
    grip.closedDeg = e.gripClosedDeg;
    grip.minDeg = app::kGripperMinDeg;
    grip.maxDeg = app::kGripperMaxDeg;
    grip.speedDegPerS = app::kGripperSpeedDegPerS;
    grip.settleMs = app::kGripperSettleMs;
    grip.pulseMinUs = hw.pulseMinUs;
    grip.pulseMaxUs = hw.pulseMaxUs;
    gripper.begin(grip);

    MachineOptions opts;
    opts.wristFollowsTravel = true;       // the sensor faces where the arm goes
    opts.manualIgnoresInterlocks = false;  // MANUAL: the obstacle alarm still freezes
    opts.consoleJogOnlyInIdle = true;     // STOP: nothing moves
    machine.begin(cfg, opts);

    wifiBegin(appNetworkConfig());
    const DeviceSettings net = settings::active();
    scada.begin(net.scadaHost.c_str(), net.scadaPort, net.scadaStatusPath.c_str(),
                net.scadaAlarmPath.c_str());
    netapply::begin(scada);  // SET ... applies at once

    recovery.begin(machine, gripper);

    // permit = 1: an active obstacle alarm keeps STOP. Otherwise the
    // recovery opens the gripper and moves home -> IDLE.
    machine.setPermitGuard([]() {
        if (obstacle.alarmActive()) {
            Serial.printf("[%lu] permit refused: obstacle alarm active\n", millis());
            return false;
        }
        return true;
    });
    machine.onRecover([]() { recovery.request(); });
    machine.onStatus([](const char *status) { scada.reportStatus(status); });
    scada.reportStatus(machine.status());  // "stop" after boot

    console.begin(Serial);
    hmi::begin(console, driver, machine, "arm", addInfo, handleAppCommand);
    hmi::setConfigGuard([]() -> const char * {
        return idleOrStop() ? nullptr : "only in IDLE or STOP";
    });

    // 4.8 get obstacle distance
    api.addReadEndpoint("/controller/get-obstacle-distance",
                        [](JsonObject out) { out["distance"] = obstacle.distanceMm(); });
    api.begin();
    cloud.begin(driver, machine, NET_CLOUD_URL, NET_CLOUD_TOKEN);  // web twin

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
    Serial.println(F("\n=== Arm controller ==="));
    console.printWorkspace();
    console.printStatus();
    console.printHelp();
    Serial.println(F("GRIP OPEN|CLOSE : Open / close the gripper (IDLE only)"));
    Serial.println(F("GRIP <angle>    : Gripper servo angle 90 ~ 180, GRIP OFF = servo limp"));
    Serial.println(F("PRM <key> ...   : Engineering parameters (IDLE or STOP), PRM alone = keys"));
}

void loop() {
    console.poll();
    delay(2);
}
