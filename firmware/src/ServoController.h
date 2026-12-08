#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include <Servo.h>

#include "kinematics.h"
#include "planner.h"

namespace shy_guy {

constexpr std::uint8_t kUnassignedServoPin = 0xFF;

// Path playback motion limits. Speed and acceleration apply to the fastest
// joint at each moment, in radians per second (and per second squared).
// 0.785 rad/s = 45 deg/s; 1.571 rad/s^2 = 90 deg/s^2, so the arm takes about
// half a second to speed up and half a second to slow down.
constexpr float kPlaybackMaxJointSpeed = 0.785f;
constexpr float kPlaybackMaxJointAccel = 1.571f;
constexpr std::uint32_t kPlaybackPeriodMs = 20;

struct ServoCalibration {
  std::uint8_t pin;
  float minJointRadians;  // robot/DH q lower limit, radians
  float maxJointRadians;  // robot/DH q upper limit, radians
  int minPulseMicroseconds;
  int maxPulseMicroseconds;
  bool reversed;
  bool calibrated;
};

class ServoController {
 public:
  bool begin(const std::array<ServoCalibration, kJointCount>& calibration,
             const JointAngles& initialQ);
  bool command(const JointAngles& q);
  // Plays a converged path with a trapezoidal velocity profile: it speeds up,
  // cruises and slows down along the path instead of stepping through the
  // waypoints at a fixed rate.
  bool playPath(const PlannerResult& result,
                float maxJointSpeed = kPlaybackMaxJointSpeed,
                float maxJointAccel = kPlaybackMaxJointAccel);
  bool ready() const { return ready_; }

 private:
  bool pulseForAngle(std::size_t joint, float angle,
                     int& pulseMicroseconds) const;
  bool ready_ = false;
  std::array<ServoCalibration, kJointCount> calibration_{};
  Servo servos_[kJointCount];
};

}  // namespace shy_guy
