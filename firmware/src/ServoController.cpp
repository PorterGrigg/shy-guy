#include "ServoController.h"

#include <Arduino.h>
#include <cmath>

namespace shy_guy {

bool ServoController::begin(
    const std::array<ServoCalibration, kJointCount>& calibration,
    const JointAngles& initialQ) {
  if (ready_) {
    return true;
  }

  calibration_ = calibration;
  int centerPulses[kJointCount]{};
  int homePulses[kJointCount]{};
  JointAngles centerQ{};
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const ServoCalibration& item = calibration[i];
    centerQ[i] = 0.5f * (item.minJointRadians + item.maxJointRadians);
    if (!item.calibrated || item.pin == kUnassignedServoPin ||
        !(item.minJointRadians < item.maxJointRadians) ||
        item.minPulseMicroseconds <= 0 ||
        !(item.minPulseMicroseconds < item.maxPulseMicroseconds) ||
        !pulseForAngle(i, centerQ[i], centerPulses[i]) ||
        !pulseForAngle(i, initialQ[i], homePulses[i])) {
      return false;
    }
  }

  for (std::size_t i = 0; i < kJointCount; ++i) {
    servos_[i].attach(calibration_[i].pin,
                      calibration_[i].minPulseMicroseconds,
                      calibration_[i].maxPulseMicroseconds);
    servos_[i].writeMicroseconds(centerPulses[i]);
  }
  ready_ = true;

  // Establish a known commanded center, then approach the configured home
  // pose in small steps. This smooths the commanded trajectory; it cannot
  // measure the shaft's actual position through the standard servo interface.
  delay(500);
  constexpr std::size_t kStartupSteps = 50;
  constexpr std::uint32_t kStartupStepDelayMs = 20;
  for (std::size_t step = 1; step <= kStartupSteps; ++step) {
    const float fraction = static_cast<float>(step) / kStartupSteps;
    JointAngles q{};
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      q[joint] = centerQ[joint] + fraction * (initialQ[joint] - centerQ[joint]);
    }
    if (!command(q)) {
      ready_ = false;
      for (std::size_t joint = 0; joint < kJointCount; ++joint) {
        servos_[joint].detach();
      }
      return false;
    }
    delay(kStartupStepDelayMs);
  }
  delay(500);
  return true;
}

bool ServoController::command(const JointAngles& q) {
  if (!ready_) {
    return false;
  }

  int pulseMicroseconds[kJointCount]{};
  for (std::size_t i = 0; i < kJointCount; ++i) {
    if (!pulseForAngle(i, q[i], pulseMicroseconds[i])) {
      return false;
    }
  }

  for (std::size_t i = 0; i < kJointCount; ++i) {
    servos_[i].writeMicroseconds(pulseMicroseconds[i]);
  }
  return true;
}

bool ServoController::pulseForAngle(std::size_t joint, float angle,
                                    int& pulseMicroseconds) const {
  if (joint >= kJointCount || !std::isfinite(angle)) {
    return false;
  }
  const ServoCalibration& item = calibration_[joint];
  if (angle < item.minJointRadians || angle > item.maxJointRadians ||
      !(item.minJointRadians < item.maxJointRadians)) {
    return false;
  }

  float fraction = (angle - item.minJointRadians) /
                   (item.maxJointRadians - item.minJointRadians);
  if (item.reversed) {
    fraction = 1.0f - fraction;
  }
  pulseMicroseconds = static_cast<int>(std::lround(
      item.minPulseMicroseconds +
      fraction * (item.maxPulseMicroseconds - item.minPulseMicroseconds)));
  return true;
}

bool ServoController::playPath(const PlannerResult& result,
                               std::uint32_t waypointDelayMs) {
  if (!ready_ || result.status != PlannerStatus::Converged ||
      result.pathLength == 0 || result.pathLength > result.path.size()) {
    return false;
  }

  // Validate every joint in the full path before sending any servo command.
  int pulseMicroseconds[kJointCount]{};
  for (std::size_t waypoint = 0; waypoint < result.pathLength; ++waypoint) {
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      if (!pulseForAngle(joint, result.path[waypoint][joint],
                         pulseMicroseconds[joint])) {
        return false;
      }
    }
  }

  for (std::size_t i = 0; i < result.pathLength; ++i) {
    if (!command(result.path[i])) {
      return false;
    }
    delay(waypointDelayMs);
  }
  return true;
}

}  // namespace shy_guy
