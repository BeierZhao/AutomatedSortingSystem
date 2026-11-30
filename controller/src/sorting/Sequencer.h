// Sequence control of the sorting build (controller/README.md, "Sequence
// control"). One FreeRTOS task runs either
//
//  - the recovery after permit = 1 (STOP -> IDLE): open the gripper, move
//    the arm home, then ArmMachine::finishRecovery(); or
//  - AUTO after /start: per part, home -> "moving conveyor" until the part
//    sensor fires -> "read label" (3.1) -> "generate trajectory" (position
//    config 4.1) -> "pick up" -> "place" -> report 2.3, and again. When the
//    belt runs its feed max distance without a part, back to IDLE.
//
// It also owns the latched alarms (vision fault, unreadable part ID, no
// repository, unreachable target): raising one reports 2.2 and stops the
// machine; they are cleared (2.2 with false) by the next permit = 1.
#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <functional>
#include <vector>

#include "ArmMachine.h"
#include "Conveyor.h"
#include "Gripper.h"
#include "PartSensor.h"
#include "PositionConfig.h"
#include "ScadaClient.h"
#include "VisionClient.h"

class Sequencer {
public:
    struct Deps {
        ArmMachine *machine;
        Conveyor *conveyor;
        Gripper *gripper;
        PartSensor *sensor;
        PositionConfig *positions;
        ScadaClient *scada;
    };

    void begin(const Deps &deps);

    // ArmMachine::onRecover: queue the recovery. Never blocks.
    void requestRecovery();
    // /start: IDLE -> AUTO. Ignored (false) outside IDLE or while the task
    // is still busy with an earlier run.
    bool start();

    // Permit guard: clears (reports false) every latched alarm.
    void clearLatchedAlarms();
    // Raises a latched alarm and stops the machine.
    void raiseAlarm(const char *message);

    // For the serial panel's INFO line.
    void info(JsonObject out);

private:
    enum class Request : uint8_t { kRecover, kAuto };
    enum class Feed : uint8_t { kPart, kNoPart, kAborted };

    static void taskEntry(void *self);
    void taskLoop();
    void runRecovery();
    void runAuto();
    bool cycle();  // one part; false ends AUTO

    bool alive();
    OpResult waitOp(const std::function<OpResult(ArmMachine::DoneFn)> &start);
    bool moveTo(float x, float y, float z, const char *what);
    bool moveHome();
    bool gripperTo(bool open);
    Feed feed();
    // Ends a part that could not be sorted: 2.3 with "manual" / false.
    void reportManual(const PartLabel &label);
    void failPart(const PartLabel &label, const char *alarm);

    Deps d_ = {};
    QueueHandle_t queue_ = nullptr;
    SemaphoreHandle_t doneSem_ = nullptr;
    SemaphoreHandle_t mutex_ = nullptr;
    volatile OpResult doneResult_ = OpResult::kRejected;
    volatile bool busy_ = false;
    bool recoveryRun_ = false;  // which run alive() checks
    std::vector<String> latched_;
    uint32_t sorted_ = 0;
    uint32_t manualParts_ = 0;
    String lastPart_;
};
