#pragma once

#include <array>

#include "ServoController.h"

namespace shy_guy {

// Measured servo shaft angles at DH q=0 are 90, 5, 90, and 160 degrees.
// Directions for increasing q are reversed on joints 1 and 4. The safe q
// ranges below map through each joint's pulse endpoints, including the 5-degree
// joint-2 zero offset (556 us at q=0).
constexpr bool kBenchServoTestMode = false;
const std::array<ServoCalibration, kJointCount> kServoCalibration{{
    {2, -1.5707963f, 1.5707963f, 500, 2500, true, true},
    {3, 0.0f, 3.0543262f, 556, 2500, false, true},
    {4, -1.5707963f, 1.5707963f, 500, 2500, false, true},
    {5, -0.3490659f, 2.7925268f, 500, 2500, true, true},
}};

// The user confirmed the physical DH q=0 pose as the desired startup home.
constexpr bool kHomePoseConfirmed = true;
const JointAngles kHomePose{{0.0f, 0.0f, 0.0f, 0.0f}};

}  // namespace shy_guy
