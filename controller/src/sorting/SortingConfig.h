// Settings of the sorting build that are not network settings.
#pragma once

#include <stdint.h>

namespace sorting {

// Conveyor: 28BYJ-48 + ULN2003, values measured with the conveyor test
// sketch ("Conveyer System/ESP"). 4096 half steps per turn of the motor
// output shaft, drive roller 31 mm: 4096 / (pi * 31) = 42.06 half steps/mm.
const float kConveyorStepsPerMm = 4096.0f / (3.14159265f * 31.0f);
// Time per half step. 1500 us is confirmed working; 1000 us gives more
// torque margin. 1500 us is about 15.8 mm/s.
const uint32_t kConveyorStepIntervalUs = 1500;
// `direction` = true (interface 4.4) runs the belt the way the test sketch
// does (feed direction). Set to true if the belt runs the wrong way.
const bool kConveyorForwardReversed = false;
// Largest distance accepted by move-conveyor, in mm. 470 mm takes about
// 30 s, the gateway's motion timeout.
const int32_t kConveyorMaxDistanceMm = 470;

// KY-032 part sensor debounce.
const uint32_t kPartSensorDebounceMs = 30;

// Gripper servo angles (0 to 180 servo command). Measured on the gripper:
// 90 = open, 180 = closed. The TCP offset is in lib/ToolHead/ToolHead.h.
const float kGripperOpenDeg = 90.0f;
const float kGripperClosedDeg = 180.0f;
// Mechanical range of the gripper servo: "GRIP <angle>" and the open /
// closed engineering parameters (PRM GRIP) must stay inside it.
const float kGripperMinDeg = 90.0f;
const float kGripperMaxDeg = 180.0f;
// Speed of the commanded angle, deg/s (0 = jump). 180 deg/s: open to
// closed in 0.5 s. busy() stays true for the settle time after that.
const float kGripperSpeedDegPerS = 180.0f;
const uint32_t kGripperSettleMs = 200;
// LEDC channel. ArmDriver uses channels 0 to 3 for the joints.
const int kGripperLedcChannel = 4;

// ---- Defaults of the engineering parameters (EngParams.h) ----
// Everything below can be changed on the serial HMI (PRM ...) and is then
// kept in flash. The gripper angles above are the defaults too.

// Height above the dock / repository point where the vertical approach
// starts, mm.
const float kApproachHeightMm = 40.0f;
// AUTO: the belt runs at most this far waiting for a part; without one the
// sequence ends and the machine goes back to IDLE. 940 mm takes about 60 s.
const int32_t kFeedMaxDistanceMm = 940;
// Vision phone (3.1 read part label). Port and path of the Vision app.
const char *const kVisionHost = "192.168.1.60";
const uint16_t kVisionPort = 8080;
const char *const kVisionPath = "/vision/read-part-label";
// The app's own capture timeout is 8 s, so wait a little longer.
const uint32_t kVisionTimeoutMs = 12000;
// Serial console baud rate.
const uint32_t kSerialBaud = 115200;

}  // namespace sorting
