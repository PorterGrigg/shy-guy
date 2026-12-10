#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "DemoScenarios.h"
#include "JointPlanner.h"
#include "RobotConfig.h"

namespace {

constexpr std::size_t kMaxViewerWaypoints = 400;

void printUsage(const char* executable) {
  std::cerr << "Usage: " << executable
            << " [--all | --scenario 0..3] [--initial-q q1,q2,q3,q4]"
               " [--output path.csv]\n"
            << "Default: plan tests 0..3 from confirmed home, carrying the"
               " commanded endpoint forward only after converged plans.\n";
}

bool parseInitialQ(const std::string& text, shy_guy::JointAngles& q) {
  std::stringstream input(text);
  std::string field;
  for (std::size_t i = 0; i < shy_guy::kJointCount; ++i) {
    if (!std::getline(input, field, ',')) {
      return false;
    }
    char* end = nullptr;
    const float value = std::strtof(field.c_str(), &end);
    if (end == field.c_str() || *end != '\0' || !std::isfinite(value)) {
      return false;
    }
    q[i] = value;
  }
  return !std::getline(input, field, ',');
}

const char* statusName(shy_guy::PlannerStatus status) {
  switch (status) {
    case shy_guy::PlannerStatus::NotRun:
      return "NotRun";
    case shy_guy::PlannerStatus::Converged:
      return "Converged";
    case shy_guy::PlannerStatus::MaxIterations:
      return "MaxIterations";
    case shy_guy::PlannerStatus::SingularSystem:
      return "SingularSystem";
    case shy_guy::PlannerStatus::InvalidInput:
      return "InvalidInput";
    case shy_guy::PlannerStatus::JointLimitViolation:
      return "JointLimitViolation";
    case shy_guy::PlannerStatus::SelfCollisionUnresolved:
      return "SelfCollisionUnresolved";
    case shy_guy::PlannerStatus::ObstacleCoincidence:
      return "ObstacleCoincidence";
  }
  return "Unknown";
}

bool writeViewerRecord(std::ostream& output, unsigned int scenarioIndex,
                       const shy_guy::DemoScenario& scenario,
                       const shy_guy::PlannerResult& result) {
  if (result.pathLength == 0 || result.pathLength > result.path.size()) {
    return false;
  }

  const std::size_t count =
      std::min(result.pathLength, kMaxViewerWaypoints);
  output << std::fixed << std::setprecision(3)
         << "PATH_BEGIN,2," << scenarioIndex << ',' << count << ','
         << static_cast<unsigned int>(result.status) << ','
         << scenario.goalMillimeters.x << ',' << scenario.goalMillimeters.y
         << ',' << scenario.goalMillimeters.z << ','
         << scenario.obstacleMillimeters.x << ','
         << scenario.obstacleMillimeters.y << ','
         << scenario.obstacleMillimeters.z << ','
         << scenario.obstacleRadiusMillimeters << '\n';

  output << std::setprecision(6);
  for (std::size_t waypoint = 0; waypoint < count; ++waypoint) {
    const std::size_t sourceIndex =
        count == 1 ? 0 : waypoint * (result.pathLength - 1) / (count - 1);
    output << "PATH_Q," << waypoint;
    for (std::size_t joint = 0; joint < shy_guy::kJointCount; ++joint) {
      output << ',' << result.path[sourceIndex][joint];
    }
    output << '\n';
  }
  output << "PATH_END\n";
  return output.good();
}

}  // namespace

int main(int argc, char** argv) {
  bool allScenarios = true;
  unsigned int selectedScenario = 0;
  std::string outputPath = "planner_paths.csv";
  shy_guy::JointAngles currentQ = shy_guy::kHomePose;

  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    if (argument == "--all") {
      allScenarios = true;
    } else if (argument == "--scenario" && i + 1 < argc) {
      char* end = nullptr;
      const long value = std::strtol(argv[++i], &end, 10);
      if (end == argv[i] || *end != '\0' || value < 0 ||
          value >= static_cast<long>(shy_guy::kDemoScenarioCount)) {
        printUsage(argv[0]);
        return 2;
      }
      selectedScenario = static_cast<unsigned int>(value);
      allScenarios = false;
    } else if (argument == "--initial-q" && i + 1 < argc) {
      if (!parseInitialQ(argv[++i], currentQ)) {
        std::cerr << "--initial-q must contain four comma-separated radians.\n";
        return 2;
      }
    } else if (argument == "--output" && i + 1 < argc) {
      outputPath = argv[++i];
    } else {
      printUsage(argv[0]);
      return 2;
    }
  }

  std::ofstream output(outputPath.c_str(), std::ios::out | std::ios::trunc);
  if (!output) {
    std::cerr << "Could not open output file: " << outputPath << '\n';
    return 1;
  }

  const unsigned int first = allScenarios ? 0 : selectedScenario;
  const unsigned int last =
      allScenarios ? static_cast<unsigned int>(shy_guy::kDemoScenarioCount)
                   : selectedScenario + 1;
  shy_guy::JointPlanner planner;
  bool everyScenarioConverged = true;

  for (unsigned int index = first; index < last; ++index) {
    const shy_guy::DemoState state =
        static_cast<shy_guy::DemoState>(index);
    const shy_guy::DemoScenario& scenario = shy_guy::scenarioFor(state);
    shy_guy::PlannerResult result;
    const bool converged = planner.plan(scenario, currentQ,
                                        shy_guy::kRobotJointLimits, result);

    std::cout << scenario.name << ": " << statusName(result.status)
              << ", iterations=" << result.iterations
              << ", waypoints=" << result.pathLength
              << ", final error="
              << result.finalPositionError * shy_guy::kMillimetersPerModelUnit
              << " mm\n";

    if (result.pathLength > 0 &&
        !writeViewerRecord(output, index, scenario, result)) {
      std::cerr << "Could not write complete viewer record.\n";
      return 1;
    }

    if (converged && result.pathLength > 0) {
      currentQ = result.path[result.pathLength - 1];
    } else {
      everyScenarioConverged = false;
    }
  }

  output.close();
  if (!output) {
    std::cerr << "Failed while writing output file: " << outputPath << '\n';
    return 1;
  }
  std::cout << "Viewer records written to " << outputPath << '\n';
  return everyScenarioConverged ? 0 : 1;
}
