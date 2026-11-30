#include "Gripper.h"

#include <math.h>

namespace {
const uint32_t kPwmHz = 50;   // 20 ms frame, same as the arm servos
const uint8_t kPwmBits = 14;
const float kFrameUs = 1000000.0f / kPwmHz;
const uint32_t kTickUs = 20000;
}  // namespace

void Gripper::begin(const Config &cfg) {
    cfg_ = cfg;
    if (cfg_.minDeg > cfg_.maxDeg) {
        const float t = cfg_.minDeg;
        cfg_.minDeg = cfg_.maxDeg;
        cfg_.maxDeg = t;
    }
    attached_ = ledcSetup(cfg_.ledcChannel, kPwmHz, kPwmBits) > 0;
    if (attached_) ledcAttachPin(cfg_.pin, cfg_.ledcChannel);

    angle_ = target_ = constrain(cfg_.openDeg, cfg_.minDeg, cfg_.maxDeg);
    arrived_ = true;
    arrivedAtMs_ = millis();
    enabled_ = true;
    writeAngle(angle_);

    esp_timer_create_args_t args = {};
    args.callback = onTimer;
    args.arg = this;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "gripper";
    esp_timer_create(&args, &timer_);
    esp_timer_start_periodic(timer_, kTickUs);
}

void Gripper::writeAngle(float servoDeg) {
    if (!attached_) return;
    const float us = cfg_.pulseMinUs + servoDeg / 180.0f * (cfg_.pulseMaxUs - cfg_.pulseMinUs);
    ledcWrite(cfg_.ledcChannel, (uint32_t)lroundf(us / kFrameUs * (float)(1u << kPwmBits)));
}

float Gripper::setAngle(float servoDeg) {
    const float t = constrain(servoDeg, cfg_.minDeg, cfg_.maxDeg);
    bool wasOff;
    portENTER_CRITICAL(&mux_);
    wasOff = !enabled_;
    target_ = t;
    if (wasOff || cfg_.speedDegPerS <= 0.0f) angle_ = t;  // limp servo: position unknown
    arrived_ = false;
    enabled_ = true;
    portEXIT_CRITICAL(&mux_);
    if (wasOff || cfg_.speedDegPerS <= 0.0f) writeAngle(t);
    return t;
}

void Gripper::release() {
    portENTER_CRITICAL(&mux_);
    enabled_ = false;
    target_ = angle_;
    arrived_ = true;
    portEXIT_CRITICAL(&mux_);
    if (attached_) ledcWrite(cfg_.ledcChannel, 0);
}

void Gripper::hold() {
    portENTER_CRITICAL(&mux_);
    if (enabled_ && !arrived_) {
        target_ = angle_;
        arrived_ = true;
        arrivedAtMs_ = millis();
    }
    portEXIT_CRITICAL(&mux_);
}

void Gripper::setOpenClosed(float openDeg, float closedDeg) {
    portENTER_CRITICAL(&mux_);
    cfg_.openDeg = openDeg;
    cfg_.closedDeg = closedDeg;
    portEXIT_CRITICAL(&mux_);
}

void Gripper::onTimer(void *arg) {
    Gripper *self = static_cast<Gripper *>(arg);
    float out = 0.0f;
    bool write = false;
    portENTER_CRITICAL(&self->mux_);
    if (self->enabled_ && !self->arrived_) {
        const float step = self->cfg_.speedDegPerS * (kTickUs / 1e6f);
        const float d = self->target_ - self->angle_;
        if (self->cfg_.speedDegPerS <= 0.0f || fabsf(d) <= step) {
            self->angle_ = self->target_;
            self->arrived_ = true;
            self->arrivedAtMs_ = millis();
        } else {
            self->angle_ += d > 0 ? step : -step;
        }
        out = self->angle_;
        write = true;
    }
    portEXIT_CRITICAL(&self->mux_);
    if (write) self->writeAngle(out);
}

bool Gripper::busy() {
    portENTER_CRITICAL(&mux_);
    const bool b = enabled_ && (!arrived_ || millis() - arrivedAtMs_ < cfg_.settleMs);
    portEXIT_CRITICAL(&mux_);
    return b;
}

float Gripper::angle() {
    portENTER_CRITICAL(&mux_);
    const float a = angle_;
    portEXIT_CRITICAL(&mux_);
    return a;
}

float Gripper::target() {
    portENTER_CRITICAL(&mux_);
    const float t = target_;
    portEXIT_CRITICAL(&mux_);
    return t;
}

const char *Gripper::state() {
    if (!enabled_) return "off";
    if (busy()) return "moving";
    const float a = angle();
    if (fabsf(a - cfg_.closedDeg) < 0.5f) return "closed";
    if (fabsf(a - cfg_.openDeg) < 0.5f) return "open";
    return "custom";
}
