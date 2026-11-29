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

}  // namespace sorting
