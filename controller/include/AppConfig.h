// Settings of the arm build that are not network settings.
#pragma once

#include <stdint.h>

namespace app {

// Gripper servo angles (0 to 180 servo command). Measured on the gripper:
// 90 = open, 180 = closed. The TCP offset is in lib/ArmKinematics/ToolHead.h.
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

// Default serial console baud rate (engineering parameter PRM BAUD).
const uint32_t kSerialBaud = 115200;

}  // namespace app
