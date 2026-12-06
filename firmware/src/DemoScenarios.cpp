#include "DemoScenarios.h"

namespace shy_guy {

namespace {

// Tests 0-3 from submission.py, converted from 40 mm planner units to mm.
const DemoScenario kScenarios[kDemoScenarioCount] = {
    {"Test 0", true, {0.0f, 80.0f, 160.0f},
     {0.0f, 120.0f, 80.0f}, 40.0f},
    {"Test 1", true, {80.0f, 0.0f, 0.0f},
     {80.0f, 80.0f, 0.0f}, 40.0f},
    {"Test 2", true, {-120.0f, -40.0f, 240.0f},
     {80.0f, -140.0f, 160.0f}, 120.0f},
    {"Test 3", true, {-80.0f, -60.0f, 280.0f},
     {-80.0f, -140.0f, 160.0f}, 120.0f},
};

}  // namespace

const DemoScenario& scenarioFor(DemoState state) {
  const std::size_t index = static_cast<std::size_t>(state);
  return kScenarios[index < kDemoScenarioCount ? index : 0];
}

}  // namespace shy_guy
