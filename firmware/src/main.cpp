#include <Arduino.h>
#include <cstdio>

#include "DemoScenarios.h"
#include "DemoStateMachine.h"
#include "JointPlanner.h"
#include "ServoConfig.h"
#include "ServoController.h"

namespace {

shy_guy::DemoStateMachine demoStateMachine;
shy_guy::JointPlanner jointPlanner;
shy_guy::ServoController servoController;
shy_guy::PlannerResult planResult;
shy_guy::JointLimits configuredJointLimits() {
  shy_guy::JointLimits limits{};
  for (std::size_t joint = 0; joint < shy_guy::kJointCount; ++joint) {
    limits[joint] = {shy_guy::kServoCalibration[joint].minJointRadians,
                     shy_guy::kServoCalibration[joint].maxJointRadians};
  }
  return limits;
}
// The standard servo interface does not report measured joint angles. This
// tracks the last commanded endpoint and seeds the next demo from that pose.
shy_guy::JointAngles currentQ = shy_guy::kHomePose;

bool tryWriteTelemetryLine(const char* line, std::size_t length) {
  if (length == 0) {
    return false;
  }
  constexpr std::uint32_t kSerialBackpressureTimeoutMs = 250;
  const std::uint32_t waitStarted = millis();
  while (Serial.availableForWrite() < static_cast<int>(length)) {
    if (millis() - waitStarted >= kSerialBackpressureTimeoutMs) {
      return false;
    }
    yield();
  }
  return Serial.write(reinterpret_cast<const std::uint8_t*>(line), length) ==
         length;
}

bool sendPlannedPath(shy_guy::DemoState state,
                     const shy_guy::DemoScenario& scenario,
                     const shy_guy::PlannerResult& result) {
  if (result.pathLength == 0 || result.pathLength > result.path.size()) {
    return false;
  }

  // Bound the serial packet and viewer animation time while retaining the
  // initial and final attempted joint states.
  constexpr std::size_t kMaxTelemetryWaypoints = 400;
  const std::size_t telemetryCount =
      result.pathLength < kMaxTelemetryWaypoints ? result.pathLength
                                                  : kMaxTelemetryWaypoints;
  char line[160];
  int length = std::snprintf(
      line, sizeof(line), "PATH_BEGIN,2,%u,%u,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
      static_cast<unsigned int>(state),
      static_cast<unsigned int>(telemetryCount),
      static_cast<unsigned int>(result.status),
      scenario.goalMillimeters.x, scenario.goalMillimeters.y,
      scenario.goalMillimeters.z, scenario.obstacleMillimeters.x,
      scenario.obstacleMillimeters.y, scenario.obstacleMillimeters.z,
      scenario.obstacleRadiusMillimeters);
  if (length <= 0 || static_cast<std::size_t>(length) >= sizeof(line) ||
      !tryWriteTelemetryLine(line, static_cast<std::size_t>(length))) {
    return false;
  }

  for (std::size_t waypoint = 0; waypoint < telemetryCount; ++waypoint) {
    const std::size_t sourceIndex =
        telemetryCount == 1
            ? 0
            : waypoint * (result.pathLength - 1) / (telemetryCount - 1);
    length = std::snprintf(line, sizeof(line), "PATH_Q,%u,%.6f,%.6f,%.6f,%.6f\n",
                           static_cast<unsigned int>(waypoint),
                           result.path[sourceIndex][0],
                           result.path[sourceIndex][1],
                           result.path[sourceIndex][2],
                           result.path[sourceIndex][3]);
    if (length <= 0 || static_cast<std::size_t>(length) >= sizeof(line) ||
        !tryWriteTelemetryLine(line, static_cast<std::size_t>(length))) {
      return false;
    }
  }

  constexpr char kPathEnd[] = "PATH_END\n";
  return tryWriteTelemetryLine(kPathEnd, sizeof(kPathEnd) - 1);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Serial.println("Teensy 4.1 robot firmware scaffold");
  Serial.println("Four-joint DH table loaded from exam_robot.py.");
  const float reachUnits = shy_guy::armReach(shy_guy::kRobotDh);
  Serial.print("Nominal reach: ");
  Serial.print(reachUnits, 3);
  Serial.print(" model units (about ");
  Serial.print(reachUnits * shy_guy::kMillimetersPerModelUnit, 1);
  Serial.println(" mm).");
  if (!shy_guy::kHomePoseConfirmed && !shy_guy::kBenchServoTestMode) {
    Serial.println("Servo attach disabled until the physical home pose is confirmed.");
  } else if (servoController.begin(shy_guy::kServoCalibration, currentQ)) {
    if (shy_guy::kBenchServoTestMode) {
      Serial.println("TEMP BENCH OVERRIDE active: unloaded servo test only; do not use with robot links.");
    } else {
      Serial.println("Startup center-to-home sequence complete; demo button enabled.");
    }
  } else {
    Serial.println("Servo output disabled: pin/calibration data is incomplete.");
  }
  demoStateMachine.begin();
  Serial.println("Press the demo button to select the next scenario.");
}

void loop() {
  shy_guy::DemoState state;
  if (!demoStateMachine.poll(state)) {
    return;
  }

  const shy_guy::DemoScenario& scenario = shy_guy::scenarioFor(state);
  Serial.print("Selected: ");
  Serial.println(scenario.name);
  if (!scenario.configured) {
    Serial.println("Scenario locations have not been configured.");
    return;
  }

  if (!servoController.ready()) {
    Serial.println("Motion disabled until all four servos are calibrated.");
    return;
  }

  if (!jointPlanner.plan(scenario, currentQ, configuredJointLimits(),
                         planResult)) {
    Serial.print("Planner did not produce a converged path. Status: ");
    Serial.println(static_cast<int>(planResult.status));
    if (planResult.pathLength > 0) {
      Serial.print("Streaming an attempted path for visualization only; raw waypoints: ");
      Serial.println(planResult.pathLength);
      if (!sendPlannedPath(state, scenario, planResult)) {
        Serial.println("Attempted path stream was incomplete; start the host viewer on this USB serial port and try again.");
      } else {
        Serial.println("Attempted path sent. Servos were not commanded for this failed plan.");
      }
    }
    if (planResult.status == shy_guy::PlannerStatus::JointLimitViolation) {
      Serial.println("Planner rejected the starting pose: it is outside a configured DH joint limit.");
      return;
    }
    if (planResult.status == shy_guy::PlannerStatus::SelfCollisionUnresolved) {
      Serial.println("Planner reached the goal tolerance but could not clear the modeled self-collision distance.");
      return;
    }
    return;
  }

  Serial.print("Path ready; waypoints: ");
  Serial.println(planResult.pathLength);
  if (!sendPlannedPath(state, scenario, planResult)) {
    Serial.println("Viewer path stream was incomplete or no viewer was reading USB serial.");
  }
  if (!servoController.playPath(planResult)) {
    Serial.println("Servo path was rejected; check joint calibration and limits.");
    return;
  }
  currentQ = planResult.path[planResult.pathLength - 1];
}
