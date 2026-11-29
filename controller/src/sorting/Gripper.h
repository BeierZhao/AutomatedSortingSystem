// Gripper of the sorting build: one hobby servo, 90 deg = open, 180 deg =
// closed (SortingConfig.h). The TCP offset of the closed gripper is in
// lib/ToolHead/ToolHead.h.
//
// The servo is driven with LEDC directly, like the arm joints (ArmDriver
// uses LEDC channels 0 to 3, the gripper the channel given to begin()).
// The commanded angle moves toward the target at a limited speed from a
// 20 ms esp_timer, so no call blocks. The servo has no feedback: busy()
// is true until the commanded angle reached the target plus a settle time.
//
// All methods are safe to call from any task.
#pragma once

#include <Arduino.h>
#include <esp_timer.h>

class Gripper {
public:
    struct Config {
        int pin = -1;
        int ledcChannel = 4;
        float openDeg = 90.0f;
        float closedDeg = 180.0f;
        float minDeg = 90.0f;      // servo angles accepted by setAngle()
        float maxDeg = 180.0f;
        float speedDegPerS = 180.0f;  // 0 = jump to the target
        uint32_t settleMs = 200;
        int pulseMinUs = 544;      // servo angle 0
        int pulseMaxUs = 2400;     // servo angle 180
    };

    // Attaches the servo and drives it to the open position at once (no
    // feedback, so it jumps there at power-up, like the arm).
    void begin(const Config &cfg);

    void open() { setAngle(cfg_.openDeg); }
    void close() { setAngle(cfg_.closedDeg); }
    // Moves to a servo angle, clamped to minDeg..maxDeg. Turns the PWM back
    // on after release(). Returns the clamped target.
    float setAngle(float servoDeg);
    // Stops the PWM, so the servo goes limp (it no longer holds a part).
    void release();
    // Stops a running open / close where the commanded angle is now. STOP
    // keeps the gripper as it is, so a held part is not dropped.
    void hold();
    // Replaces the open / closed angles (engineering parameters). The caller
    // keeps them within minDeg..maxDeg.
    void setOpenClosed(float openDeg, float closedDeg);

    bool attached() const { return attached_; }
    bool busy();
    float angle();   // commanded servo angle now
    float target();
    // "open", "closed", "moving", "custom" (stopped between the two) or "off".
    const char *state();
    const Config &config() const { return cfg_; }

private:
    static void onTimer(void *self);
    void writeAngle(float servoDeg);

    Config cfg_;
    bool attached_ = false;
    bool enabled_ = false;  // PWM output on
    esp_timer_handle_t timer_ = nullptr;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    float angle_ = 0.0f;
    float target_ = 0.0f;
    uint32_t arrivedAtMs_ = 0;
    bool arrived_ = true;
};
