#include "Recovery.h"

using namespace arm;

void Recovery::begin(ArmMachine &machine, Gripper &gripper) {
    machine_ = &machine;
    gripper_ = &gripper;
    doneSem_ = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(taskEntry, "recovery", 4096, this, 2, &task_, 0);
}

void Recovery::request() {
    if (task_) xTaskNotifyGive(task_);
}

void Recovery::taskEntry(void *self) { static_cast<Recovery *>(self)->taskLoop(); }

void Recovery::taskLoop() {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        run();
    }
}

void Recovery::run() {
    Serial.printf("[%lu] Recovery: open gripper, move home\n", millis());
    if (openGripper() && moveHome()) {
        machine_->finishRecovery();
        Serial.printf("[%lu] Recovery done, IDLE\n", millis());
    }
}

bool Recovery::openGripper() {
    if (!machine_->recoveryActive()) return false;
    gripper_->open();
    while (gripper_->busy()) {
        if (!machine_->recoveryActive()) {
            gripper_->hold();  // STOP keeps the gripper as it is
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return machine_->recoveryActive();
}

bool Recovery::moveHome() {
    if (!machine_->recoveryActive()) return false;
    xSemaphoreTake(doneSem_, 0);  // forget a stale give
    const OpResult r =
        machine_->recoveryMoveJoints(machine_->config().home, [this](OpResult result) {
            doneResult_ = result;
            xSemaphoreGive(doneSem_);
        });
    OpResult result = r;
    if (r == OpResult::kPending) {
        // The machine calls `done` exactly once after kPending.
        xSemaphoreTake(doneSem_, portMAX_DELAY);
        result = doneResult_;
    }
    if (result == OpResult::kSuccess) return machine_->recoveryActive();
    if (machine_->recoveryActive()) {
        // Refused although nothing interrupted it (home outside the limits,
        // obstacle): stop rather than sit in an undefined state.
        Serial.printf("[%lu] Recovery: move home refused (%s), STOP\n", millis(),
                      opResultText(result));
        machine_->faultStop();
    }
    return false;
}
