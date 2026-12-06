#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include <Servo.h>

#include "kinematics.h"
#include "planner.h"

namespace shy_guy {

constexpr std::uint8_t kUnassignedServoPin = 0xFF;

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
  bool playPath(const PlannerResult& result,
                std::uint32_t waypointDelayMs = 20);
  bool ready() const { return ready_; }

 private:
  bool pulseForAngle(std::size_t joint, float angle,
                     int& pulseMicroseconds) const;
  bool ready_ = false;
  std::array<ServoCalibration, kJointCount> calibration_{};
  Servo servos_[kJointCount];
};

}  // namespace shy_guy
