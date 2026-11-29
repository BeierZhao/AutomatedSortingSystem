#include "Conveyor.h"

#include <math.h>

struct Conveyor::Lock {
    explicit Lock(SemaphoreHandle_t m) : m_(m) { xSemaphoreTake(m_, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(m_); }
    SemaphoreHandle_t m_;
};

namespace {
// Guards stepsLeft_ / phase_ between the timer callback and stop().
portMUX_TYPE g_stepMux = portMUX_INITIALIZER_UNLOCKED;

// 28BYJ-48 half-step sequence, IN1 to IN4 (same as the conveyor test sketch).
const uint8_t kSequence[8][4] = {
    {1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
    {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1},
};
}  // namespace

void Conveyor::begin(const int coilPins[4], float stepsPerMm, uint32_t stepIntervalUs,
                     bool forwardReversed) {
    for (int i = 0; i < 4; i++) {
        coil_[i] = coilPins[i];
        pinMode(coil_[i], OUTPUT);
    }
    writeCoils(-1);
    stepsPerMm_ = stepsPerMm;
    stepIntervalUs_ = stepIntervalUs < 50 ? 50 : stepIntervalUs;  // esp_timer minimum
    forwardReversed_ = forwardReversed;

    mutex_ = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(taskEntry, "conveyor", 4096, this, 3, &task_, 1);

    esp_timer_create_args_t args = {};
    args.callback = onTimer;
    args.arg = this;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "conveyor";
    esp_timer_create(&args, &timer_);
}

void Conveyor::writeCoils(int phase) {
    for (int i = 0; i < 4; i++) {
        gpio_set_level((gpio_num_t)coil_[i], phase < 0 ? 0 : kSequence[phase][i]);
    }
}

bool Conveyor::start(bool direction, uint32_t distanceMm, DoneFn done) {
    Lock lock(mutex_);
    if (pending_) return false;
    const uint32_t steps = (uint32_t)lround((double)distanceMm * stepsPerMm_);
    pending_ = true;
    done_ = std::move(done);
    Serial.printf("[%lu] Conveyor: %s %lu mm (%lu half steps)\n", millis(),
                  direction ? "forward" : "backward", (unsigned long)distanceMm,
                  (unsigned long)steps);

    if (steps == 0) {
        xTaskNotifyGive(task_);  // completes in the conveyor task
        return true;
    }
    portENTER_CRITICAL(&g_stepMux);
    stepsLeft_ = steps;
    stepDir_ = (direction != forwardReversed_) ? 1 : -1;
    portEXIT_CRITICAL(&g_stepMux);
    esp_timer_start_periodic(timer_, stepIntervalUs_);
    return true;
}

bool Conveyor::busy() {
    Lock lock(mutex_);
    return pending_;
}

void Conveyor::stop() {
    esp_timer_stop(timer_);  // error if not running, which is fine
    portENTER_CRITICAL(&g_stepMux);
    stepsLeft_ = 0;
    portEXIT_CRITICAL(&g_stepMux);
    writeCoils(-1);
    finish(false);
}

void Conveyor::onTimer(void *arg) {
    Conveyor *self = static_cast<Conveyor *>(arg);
    bool last = false;
    portENTER_CRITICAL(&g_stepMux);
    if (self->stepsLeft_ > 0) {
        self->phase_ = (self->phase_ + self->stepDir_ + 8) % 8;
        self->writeCoils(self->phase_);
        last = --self->stepsLeft_ == 0;
    }
    portEXIT_CRITICAL(&g_stepMux);
    if (last) {
        esp_timer_stop(self->timer_);
        xTaskNotifyGive(self->task_);
    }
}

void Conveyor::taskEntry(void *self) { static_cast<Conveyor *>(self)->taskLoop(); }

void Conveyor::taskLoop() {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        // A notification left over from a move that stop() aborted must not
        // complete the next move: that one still has steps to go.
        portENTER_CRITICAL(&g_stepMux);
        const bool arrived = stepsLeft_ == 0;
        portEXIT_CRITICAL(&g_stepMux);
        if (arrived) finish(true);
    }
}

void Conveyor::finish(bool completed) {
    DoneFn done;
    {
        Lock lock(mutex_);
        if (!pending_) return;
        pending_ = false;
        done = std::move(done_);
        done_ = nullptr;
        writeCoils(-1);  // no holding current: the 28BYJ-48 gets hot
    }
    Serial.printf("[%lu] Conveyor: %s\n", millis(), completed ? "arrived" : "stopped");
    if (done) done(completed);
}
