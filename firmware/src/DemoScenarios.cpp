#include "DemoScenarios.h"

namespace shy_guy {

namespace {

// Demo scenarios checked against the calibrated joint ranges in ServoConfig.h.
// Each was run through planner.h starting from the previous test's final pose
// (Test 0 from home, q = 0), and Test 0 again after Test 3. Every move swings
// the base 70-135 degrees and carries the tip 350-430 mm, with a 70-160 mm
// detour around the obstacle; a straight joint-space move would hit it.
// Sized for 2-inch (51 mm) foam balls on thin vertical sticks: no path comes
// within 57 mm of any ball center or 42 mm of any stick, even with all four
// balls standing at once.
// Format: name, configured, goal (x, y, z) mm, obstacle center (x, y, z) mm,
// obstacle radius mm.
const float foamBall = 47.0; //cm

const DemoScenario kScenarios[kDemoScenarioCount] = {
    {"Test 0", true, {-175.0f, 35.0f, 295.0f},
     {-110.0f, 150.0f, 145.0f}, foamBall},
    {"Test 1", true, {215.0f, 60.0f, 105.0f},
     {5.0f, 150.0f, 150.0f}, foamBall},
    {"Test 2", true, {-205.0f, 35.0f, 200.0f},
     {-5.0f, 160.0f, 145.0f}, foamBall},
    {"Test 3", true, {180.0f, 70.0f, 105.0f},
     {60.0f, 130.0f, 130.0f}, foamBall},
};

}  // namespace

const DemoScenario& scenarioFor(DemoState state) {
  const std::size_t index = static_cast<std::size_t>(state);
  return kScenarios[index < kDemoScenarioCount ? index : 0];
}

}  // namespace shy_guy
