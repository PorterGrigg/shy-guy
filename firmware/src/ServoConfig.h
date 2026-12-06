#pragma once

#include <array>

#include "ServoController.h"

namespace shy_guy {

// Joint 1-4 signal pins are D3-D6. minJointRadians/maxJointRadians are the
// allowed q ranges for the robot's DH model, in radians; they are not assumed
// to be 0-180 or the servo's raw shaft-angle coordinates. Calibrate those q
// endpoints against pulse widths after testing each mounted joint. Outputs
// stay disabled while calibrated is false.
const std::array<ServoCalibration, kJointCount> kServoCalibration{{
    {3, 0.0f, 0.0f, 0, 0, false, false},
    {4, 0.0f, 0.0f, 0, 0, false, false},
    {5, 0.0f, 0.0f, 0, 0, false, false},
    {6, 0.0f, 0.0f, 0, 0, false, false},
}};

// Set true only after the arm's physical startup pose is established and
// represented by this joint-angle vector.
constexpr bool kHomePoseConfirmed = false;
const JointAngles kHomePose{{0.0f, 0.0f, 0.0f, 0.0f}};

}  // namespace shy_guy
