#pragma once

#include "DemoScenarios.h"
#include "planner.h"

namespace shy_guy {

class JointPlanner {
 public:
  bool plan(const DemoScenario& scenario, const JointAngles& initialQ,
            const JointLimits& jointLimits, PlannerResult& result) const;
};

}  // namespace shy_guy
