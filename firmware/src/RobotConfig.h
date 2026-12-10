#pragma once

#include "kinematics.h"

namespace shy_guy {

// Shared by the Teensy firmware and the host-side planner runner. Joint limits
// are DH coordinates in radians, measured from the confirmed q=0 home pose.
const JointLimits kRobotJointLimits{{
    {-1.5707963f, 1.5707963f},
    {0.0f, 3.0543262f},
    {-1.5707963f, 1.5707963f},
    {-0.3490659f, 2.79252680319f}, //160 -2.79252680319m 155 - 2.70526034059, 153 - 2.670353755, 150 - 2.61799387799
}};

// The user confirmed the physical DH q=0 pose as the desired startup home.
constexpr bool kHomePoseConfirmed = true;
const JointAngles kHomePose{{0.0f, 0.0f, 0.0f, 0.0f}};

}  // namespace shy_guy
