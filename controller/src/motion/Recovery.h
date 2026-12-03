// Recovery after permit = 1 (STOP -> IDLE): open the gripper, move the arm
// home, then ArmMachine::finishRecovery(). Runs in its own FreeRTOS task, so
// the permit handler never blocks. A STOP, MANUAL or obstacle during the
// recovery ends it; the machine then stays in STOP.
#pragma once

#include <Arduino.h>

#include "ArmMachine.h"
#include "Gripper.h"

class Recovery {
public:
    void begin(ArmMachine &machine, Gripper &gripper);

    // ArmMachine::onRecover: queue the recovery. Never blocks.
    void request();

private:
    static void taskEntry(void *self);
    void taskLoop();
    void run();
    bool openGripper();
    bool moveHome();

    ArmMachine *machine_ = nullptr;
    Gripper *gripper_ = nullptr;
    TaskHandle_t task_ = nullptr;
    SemaphoreHandle_t doneSem_ = nullptr;
    volatile OpResult doneResult_ = OpResult::kRejected;
};
