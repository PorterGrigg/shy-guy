#pragma once

#include <cstddef>
#include <cstdint>

#include "kinematics.h"

namespace shy_guy {

enum class DemoState : std::uint8_t { Test0 = 0, Test1, Test2, Test3 };
constexpr std::size_t kDemoScenarioCount = 4;

struct DemoScenario {
  const char* name;
  bool configured;
  Vec3 goalMillimeters;
  Vec3 obstacleMillimeters;
  float obstacleRadiusMillimeters;
};

const DemoScenario& scenarioFor(DemoState state);

}  // namespace shy_guy
