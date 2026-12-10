#pragma once

#include <array>

#include "RobotConfig.h"
#include "ServoController.h"

namespace shy_guy {

// Configured servo shaft angles at DH q=0 are 90, 5, 90, and 155 degrees.
// Directions for increasing q are reversed on joints 1 and 4. The safe q
// ranges below map through each joint's pulse endpoints. Joint 4's reduced
// maximum pulse sets q=0 to 155 degrees while retaining its DH limits.
// Joint 2's 5-degree zero offset is 556 us.
constexpr bool kBenchServoTestMode = false;
const std::array<ServoCalibration, kJointCount> kServoCalibration{{
    {2, kRobotJointLimits[0].minRadians, kRobotJointLimits[0].maxRadians,
     500, 2500, true, true},
    {3, kRobotJointLimits[1].minRadians, kRobotJointLimits[1].maxRadians,
     556, 2500, false, true},
    {4, kRobotJointLimits[2].minRadians, kRobotJointLimits[2].maxRadians,
     500, 2500, false, true},
    {5, kRobotJointLimits[3].minRadians, kRobotJointLimits[3].maxRadians,
     500, 2437, true, true},
}};

}  // namespace shy_guy
