// Engineering parameters of the sorting build, set on the serial HMI only
// (never over HTTP) and kept in the ESP32's flash (NVS namespace "engcfg").
//
//   gripper open / closed servo angles   applied at once
//   joint soft limits, home pose         applied at once (ArmMachine)
//   approach height, feed max distance   applied at once (next use)
//   vision host, port, path, timeout     applied at once (next read)
//   serial baud rate                     next boot
//
// A value never stored falls back to the compile-time default
// (SortingConfig.h, ArmConfig.h). Changing the limits does not re-check the
// stored position config (4.1).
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
    float approachMm;       // height above dock / repository for the vertical moves
    int32_t feedMaxMm;      // AUTO: belt travel without a part before AUTO ends
    String visionHost;
    uint16_t visionPort;
    String visionPath;
    uint32_t visionTimeoutMs;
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
void storeApproach(float mm);
void storeFeedMax(int32_t mm);
void storeVisionHost(const String &host);
void storeVisionPort(uint16_t port);
void storeVisionPath(const String &path);
void storeVisionTimeout(uint32_t ms);
void storeBaud(uint32_t baud);

// Forgets every stored engineering parameter. Call load() again to make
// current() the defaults; the caller applies them to the hardware.
void clear();

}  // namespace eng
