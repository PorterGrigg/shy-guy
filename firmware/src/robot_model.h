#pragma once

#include "kinematics.h"

namespace shy_guy {

constexpr float kPi = 3.14159265358979323846f;

// Direct transcription of previous code/exam_robot.py.
// The user clarified that a DH value of 4 represents 160 mm and a value of 2
// represents 80 mm, so one planner length unit is 40 mm. The original Python
// comment saying meters is inconsistent with this physical scale.
constexpr float kMillimetersPerModelUnit = 40.0f;

// Minimum separation between modeled nonadjacent link centerlines.
// Change this one robot-geometry setting to tune self-collision clearance.
constexpr float kLinkSelfCollisionClearanceMillimeters = 40.0f;
// Begin soft self-collision repulsion this far before the hard clearance.
constexpr float kLinkSelfCollisionRepulsionMarginMillimeters = 8.0f;

inline float millimetersToModelUnits(float millimeters) {
  return millimeters / kMillimetersPerModelUnit;
}

inline Vec3 millimetersToModelUnits(const Vec3& millimeters) {
  return {millimetersToModelUnits(millimeters.x),
          millimetersToModelUnits(millimeters.y),
          millimetersToModelUnits(millimeters.z)};
}

// Lengths below are in 40 mm model units, matching the Python planner values.
const DhTable kRobotDh = {{
    {kPi / 2.0f, 4.0f, 0.0f, kPi / 2.0f},
    {kPi / 6.0f, 0.0f, 0.0f, kPi / 2.0f},
    {0.0f, 4.0f, 0.0f, kPi / 2.0f},
    {kPi / 6.0f, 0.0f, 2.0f, kPi / 2.0f},
}};

}  // namespace shy_guy
