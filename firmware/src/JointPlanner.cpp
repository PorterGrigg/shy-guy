#include "JointPlanner.h"

namespace shy_guy {

bool JointPlanner::plan(const DemoScenario& scenario,
                        const JointAngles& initialQ,
                        const JointLimits& jointLimits,
                        PlannerResult& result) const {
  if (!scenario.configured) {
    result.status = PlannerStatus::InvalidInput;
    result.pathLength = 0;
    return false;
  }

  PlannerInput input{};
  input.initialQ = initialQ;
  input.jointLimits = jointLimits;
  input.goal = millimetersToModelUnits(scenario.goalMillimeters);
  input.obstacle = millimetersToModelUnits(scenario.obstacleMillimeters);
  input.obstacleRadius =
      millimetersToModelUnits(scenario.obstacleRadiusMillimeters);
  return computeRobotPath(input, result);
}

}  // namespace shy_guy
