// Tool head presets: TCP offsets from the wrist point, per project.
// Plain C++. The gripper servo itself is driven by src/sorting/Gripper.
#pragma once

#include "ArmConfig.h"

namespace arm {

// 4-DOF arm: ultrasonic sensor mount.
// NOT MEASURED YET: offsets from the wrist point to the TCP, in mm.
const float kUltrasonicToolRadialOffsetMm = 0.0f;
const float kUltrasonicToolZOffsetMm = 0.0f;

// Sorting system: gripper. The TCP is the fingertip centre of the CLOSED
// gripper, 85 mm straight below the wrist point (measured on the design).
const float kGripperToolRadialOffsetMm = 0.0f;
const float kGripperToolZOffsetMm = -85.0f;

inline ToolConfig ultrasonicMountTool() {
    ToolConfig t = {kUltrasonicToolRadialOffsetMm, kUltrasonicToolZOffsetMm};
    return t;
}

inline ToolConfig gripperTool() {
    ToolConfig t = {kGripperToolRadialOffsetMm, kGripperToolZOffsetMm};
    return t;
}

}  // namespace arm
