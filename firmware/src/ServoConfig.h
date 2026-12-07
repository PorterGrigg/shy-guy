#pragma once

#include <array>

#include "ServoController.h"

namespace shy_guy {

// TEMPORARY UNASSEMBLED-SERVO BENCH TEST PROFILE. This explicit override lets
// the main firmware attach unloaded servos for an electronics/motion test.
// These symmetric +/-90-degree q ranges are a convenient bench mapping only;
// they are NOT calibrated DH limits or valid robot settings. Set this override
// false and replace the test mappings before attaching links or running demos.
constexpr bool kBenchServoTestMode = true;
const std::array<ServoCalibration, kJointCount> kServoCalibration{{
    {2, -1.5707963f, 1.5707963f, 500, 2500, false, true},
    {3, -1.5707963f, 1.5707963f, 500, 2500, false, true},
    {4, -1.5707963f, 1.5707963f, 500, 2500, false, true},
    {5, -1.5707963f, 1.5707963f, 500, 2500, false, true},
}};

// q=0 maps to the 1500 us midpoint. This neutral bench target is not a
// physically confirmed robot home pose.
constexpr bool kHomePoseConfirmed = false;
const JointAngles kHomePose{{0.0f, 0.0f, 0.0f, 0.0f}};

}  // namespace shy_guy
