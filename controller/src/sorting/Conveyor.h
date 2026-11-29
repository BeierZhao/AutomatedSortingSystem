// Conveyor for interface 4.4 move conveyor: 28BYJ-48 stepper through a
// ULN2003 board (4 coil pins, half-step sequence). Drive sequence and
// calibration from the conveyor test sketch in "Conveyer System/ESP".
//
// Half steps come from an esp_timer, so a move never blocks a task. One
// move runs at a time. It is an AuxAxis of the ArmMachine, which applies the
// permit / one-command-at-a-time rules and stops it together with the arm.
// The coils are switched off whenever the belt is not moving.
#pragma once

#include <Arduino.h>
#include <esp_timer.h>
#include <functional>

#include "ArmMachine.h"

class Conveyor : public AuxAxis {
public:
    // completed = true when the full distance was moved, false when the
    // move was aborted by stop(). Runs in the conveyor task (completed) or
    // in the task that called stop(). Called exactly once per started move.
    using DoneFn = std::function<void(bool completed)>;

    // coilPins: ULN2003 IN1 to IN4. stepIntervalUs: time per half step.
    // forwardReversed: swap the belt direction of `direction` = true.
    void begin(const int coilPins[4], float stepsPerMm, uint32_t stepIntervalUs,
               bool forwardReversed);

    // Starts a move. Returns false (and does not call `done`) if a move is
    // already running. A distance of 0 completes at once.
    bool start(bool direction, uint32_t distanceMm, DoneFn done);

    bool busy() override;
    void stop() override;

private:
    struct Lock;
    static void onTimer(void *self);
    static void taskEntry(void *self);
    void taskLoop();
    void finish(bool completed);
    void writeCoils(int phase);  // phase < 0: all coils off

    int coil_[4] = {-1, -1, -1, -1};
    float stepsPerMm_ = 1.0f;
    uint32_t stepIntervalUs_ = 1500;
    bool forwardReversed_ = false;

    esp_timer_handle_t timer_ = nullptr;
    TaskHandle_t task_ = nullptr;
    SemaphoreHandle_t mutex_ = nullptr;

    // Written by start() while the timer is stopped, then only by onTimer().
    volatile uint32_t stepsLeft_ = 0;
    volatile int8_t stepDir_ = 1;  // +1 or -1 through the half-step sequence
    int phase_ = 0;                // index in the half-step sequence

    bool pending_ = false;
    DoneFn done_;
};
