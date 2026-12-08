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
    const float linear = static_cast<float>(step) / kStartupSteps;
    // Smoothstep easing: starts and ends at zero speed.
    const float fraction = linear * linear * (3.0f - 2.0f * linear);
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

namespace {

// Path length measure: the largest single-joint change between two poses, so
// the profile's speed and acceleration limits apply to the fastest joint.
float jointDistance(const JointAngles& a, const JointAngles& b) {
  float largest = 0.0f;
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    largest = std::fmax(largest, std::fabs(b[joint] - a[joint]));
  }
  return largest;
}

}  // namespace

bool ServoController::playPath(const PlannerResult& result,
                               float maxJointSpeed, float maxJointAccel) {
  if (!ready_ || result.status != PlannerStatus::Converged ||
      result.pathLength == 0 || result.pathLength > result.path.size() ||
      !(maxJointSpeed > 0.0f) || !(maxJointAccel > 0.0f)) {
    return false;
  }

  // Validate every joint in the full path before sending any servo command.
  int pulseMicroseconds[kJointCount]{};
  float totalLength = 0.0f;
  for (std::size_t waypoint = 0; waypoint < result.pathLength; ++waypoint) {
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      if (!pulseForAngle(joint, result.path[waypoint][joint],
                         pulseMicroseconds[joint])) {
        return false;
      }
    }
    if (waypoint > 0) {
      totalLength += jointDistance(result.path[waypoint - 1],
                                   result.path[waypoint]);
    }
  }

  const JointAngles& finalQ = result.path[result.pathLength - 1];
  if (!(totalLength > 1.0e-6f)) {
    return command(finalQ);
  }

  // Trapezoidal profile in path length s(t). A short path never reaches full
  // speed and uses a triangular profile instead.
  float peakSpeed = maxJointSpeed;
  float accelTime = peakSpeed / maxJointAccel;
  float accelLength = 0.5f * maxJointAccel * accelTime * accelTime;
  if (2.0f * accelLength > totalLength) {
    peakSpeed = std::sqrt(totalLength * maxJointAccel);
    accelTime = peakSpeed / maxJointAccel;
    accelLength = 0.5f * totalLength;
  }
  const float cruiseTime = (totalLength - 2.0f * accelLength) / peakSpeed;
  const float totalTime = 2.0f * accelTime + cruiseTime;

  std::size_t segment = 0;          // path[segment] -> path[segment + 1]
  float segmentStartLength = 0.0f;  // path length at path[segment]
  const std::uint32_t startMs = millis();
  for (std::uint32_t tick = 1;; ++tick) {
    const float t = 0.001f * static_cast<float>(tick * kPlaybackPeriodMs);
    if (t >= totalTime) {
      break;
    }
    float s = 0.0f;
    if (t < accelTime) {
      s = 0.5f * maxJointAccel * t * t;
    } else if (t < accelTime + cruiseTime) {
      s = accelLength + peakSpeed * (t - accelTime);
    } else {
      const float remaining = totalTime - t;
      s = totalLength - 0.5f * maxJointAccel * remaining * remaining;
    }

    // Walk forward to the waypoint segment that contains s.
    float segmentLength = 0.0f;
    while (segment + 1 < result.pathLength) {
      segmentLength =
          jointDistance(result.path[segment], result.path[segment + 1]);
      if (segmentStartLength + segmentLength >= s ||
          segment + 2 >= result.pathLength) {
        break;
      }
      segmentStartLength += segmentLength;
      ++segment;
    }

    JointAngles q = result.path[segment];
    if (segment + 1 < result.pathLength && segmentLength > 1.0e-9f) {
      float fraction = (s - segmentStartLength) / segmentLength;
      fraction = std::fmin(1.0f, std::fmax(0.0f, fraction));
      for (std::size_t joint = 0; joint < kJointCount; ++joint) {
        q[joint] += fraction *
                    (result.path[segment + 1][joint] - result.path[segment][joint]);
      }
    }
    if (!command(q)) {
      return false;
    }

    // Hold a steady command rate even if a tick took a little longer.
    const std::uint32_t dueMs = startMs + tick * kPlaybackPeriodMs;
    while (static_cast<std::int32_t>(millis() - dueMs) < 0) {
    }
  }
  return command(finalQ);
}

}  // namespace shy_guy
