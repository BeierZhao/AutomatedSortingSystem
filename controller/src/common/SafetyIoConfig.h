// Tunable constants of the ultrasonic obstacle monitor and the joystick.
// Shared by both builds (sorting is the full build, arm4dof a subset).
// Values marked NOT MEASURED are the proposals of docs/development_guide.md
// and must be tuned on the real arm.
#pragma once

#include <stdint.h>

namespace safety {

// ---- Obstacle (NOT MEASURED) ----
const int kObstacleStopMm = 100;   // alarm raised below this distance
const int kObstacleClearMm = 150;  // alarm cleared above this distance
const int kObstacleMaxRangeMm = 4000;  // longer echoes count as "nothing in range"
const char *const kObstacleAlarmMessage = "Obstacle detected";

// ---- Joystick ----
const float kManualMaxSpeedMmPerS = 40.0f;  // TCP speed at full deflection
const float kJoystickDeadband = 0.15f;      // fraction of full deflection
// SW held this long switches manual mode on / off; shorter is a click.
const uint32_t kLongPressMs = 1000;
// Stick axis to world axis. Flip a sign if the arm moves the wrong way.
const float kJoystickXSign = 1.0f;  // VRX -> world X (forward)
const float kJoystickYSign = 1.0f;  // VRY -> world Y (side)
// In manual mode the TCP waits until the wrist (sensor) is this close to
// the direction the stick is pushed.
const float kManualWristAlignTolDeg = 15.0f;

}  // namespace safety
