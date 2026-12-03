// Engineering parameters of the arm build, set on the serial HMI only
// (never over HTTP) and kept in the ESP32's flash (NVS namespace "engcfg").
//
//   gripper open / closed servo angles   applied at once
//   joint soft limits, home pose         applied at once (ArmMachine)
//   serial baud rate                     next boot
//
// A value never stored falls back to the compile-time default
// (AppConfig.h, ArmConfig.h).
//
// All functions are safe to call from any task.
#pragma once

#include <Arduino.h>

#include "ArmConfig.h"

struct EngParams {
    float gripOpenDeg;
    float gripClosedDeg;
    float limMin[arm::kJointCount];
    float limMax[arm::kJointCount];
    arm::JointAngles home;
    uint32_t baud;
};

namespace eng {

// Reads the stored values over the defaults. `defaults` gives the arm part
// (limits, home). Call at the start of setup(), and again after clear().
void load(const arm::ArmConfig &defaults);

// The values in use now (a copy).
EngParams current();

// Baud rate this boot runs with (the stored one may differ until REBOOT).
uint32_t activeBaud();

// Store one group. They only store and update current(); the caller applies
// the value to the hardware first and stores only if that worked.
void storeGripper(float openDeg, float closedDeg);
void storeLimits(int joint, float physMin, float physMax);
void storeHome(const arm::JointAngles &home);
void storeBaud(uint32_t baud);

// Forgets every stored engineering parameter. Call load() again to make
// current() the defaults; the caller applies them to the hardware.
void clear();

}  // namespace eng
