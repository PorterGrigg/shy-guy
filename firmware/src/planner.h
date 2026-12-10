#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "robot_model.h"

namespace shy_guy {

constexpr std::size_t kMaxPlannerIterations = 5001;
constexpr std::size_t kMaxPathPoints = kMaxPlannerIterations + 2;

constexpr float selfCollisionClearanceModelUnits() {
  return kLinkSelfCollisionClearanceMillimeters / kMillimetersPerModelUnit;
}

struct PlannerInput {
  JointAngles initialQ;
  JointLimits jointLimits;  // robot joint coordinates, radians
  Vec3 goal;                 // planner length units (40 mm per unit)
  Vec3 obstacle;             // planner length units
  float obstacleRadius;      // planner length units
};

enum class PlannerStatus {
  NotRun,
  Converged,
  MaxIterations,
  SingularSystem,
  InvalidInput,
  JointLimitViolation,
  SelfCollisionUnresolved,
  ObstacleCoincidence,
};

struct PlannerResult {
  // Allocate this result statically/globally on Teensy; the fixed path buffer
  // is intentionally large enough for the Python planner's iteration limit.
  std::array<JointAngles, kMaxPathPoints> path{};
  std::size_t pathLength = 0;
  std::size_t iterations = 0;
  float finalPositionError = 0.0f;
  PlannerStatus status = PlannerStatus::NotRun;
};

inline float norm(const Vec3& value) {
  return std::sqrt(value.x * value.x + value.y * value.y + value.z * value.z);
}

inline bool isFinite(const Vec3& value) {
  return std::isfinite(value.x) && std::isfinite(value.y) &&
         std::isfinite(value.z);
}

inline Vec3 add(const Vec3& lhs, const Vec3& rhs) {
  return {lhs.x + rhs.x, lhs.y + rhs.y, lhs.z + rhs.z};
}

inline Vec3 scale(const Vec3& value, float factor) {
  return {value.x * factor, value.y * factor, value.z * factor};
}

inline float clampToRange(float value, float minimum, float maximum) {
  return value < minimum ? minimum : (value > maximum ? maximum : value);
}

inline float dot(const Vec3& lhs, const Vec3& rhs) {
  return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
}

inline bool solve3x3(float matrix[3][3], const Vec3& rhs, Vec3& solution) {
  float augmented[3][4] = {
      {matrix[0][0], matrix[0][1], matrix[0][2], rhs.x},
      {matrix[1][0], matrix[1][1], matrix[1][2], rhs.y},
      {matrix[2][0], matrix[2][1], matrix[2][2], rhs.z},
  };

  for (std::size_t column = 0; column < 3; ++column) {
    std::size_t pivot = column;
    for (std::size_t row = column + 1; row < 3; ++row) {
      if (std::fabs(augmented[row][column]) >
          std::fabs(augmented[pivot][column])) {
        pivot = row;
      }
    }
    if (std::fabs(augmented[pivot][column]) < 1.0e-9f) {
      return false;
    }
    if (pivot != column) {
      for (std::size_t j = column; j < 4; ++j) {
        const float temp = augmented[column][j];
        augmented[column][j] = augmented[pivot][j];
        augmented[pivot][j] = temp;
      }
    }

    const float divisor = augmented[column][column];
    for (std::size_t j = column; j < 4; ++j) {
      augmented[column][j] /= divisor;
    }
    for (std::size_t row = 0; row < 3; ++row) {
      if (row == column) {
        continue;
      }
      const float factor = augmented[row][column];
      for (std::size_t j = column; j < 4; ++j) {
        augmented[row][j] -= factor * augmented[column][j];
      }
    }
  }

  solution = {augmented[0][3], augmented[1][3], augmented[2][3]};
  return true;
}

template <std::size_t N>
inline bool dampedJacobianUpdate(const PositionJacobianFor<N>& jacobian,
                                 const Vec3& taskVector, float damping,
                                 JointVector<N>& qUpdate) {
  float normal[3][3]{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t col = 0; col < 3; ++col) {
      for (std::size_t joint = 0; joint < N; ++joint) {
        normal[row][col] += jacobian[row][joint] * jacobian[col][joint];
      }
    }
    normal[row][row] += damping * damping;
  }

  Vec3 dualUpdate{};
  if (!solve3x3(normal, taskVector, dualUpdate)) {
    return false;
  }

  for (std::size_t joint = 0; joint < N; ++joint) {
    qUpdate[joint] = jacobian[0][joint] * dualUpdate.x +
                     jacobian[1][joint] * dualUpdate.y +
                     jacobian[2][joint] * dualUpdate.z;
  }
  return true;
}

template <std::size_t N>
inline bool projectJointUpdateIntoNullspace(
    const PositionJacobianFor<N>& jacobian,
    const JointVector<N>& jointUpdate, float damping,
    JointVector<N>& projectedUpdate) {
  Vec3 taskEffect{};
  for (std::size_t joint = 0; joint < N; ++joint) {
    taskEffect.x += jacobian[0][joint] * jointUpdate[joint];
    taskEffect.y += jacobian[1][joint] * jointUpdate[joint];
    taskEffect.z += jacobian[2][joint] * jointUpdate[joint];
  }

  JointVector<N> taskCorrection{};
  if (!dampedJacobianUpdate(jacobian, taskEffect, damping, taskCorrection)) {
    return false;
  }
  for (std::size_t joint = 0; joint < N; ++joint) {
    projectedUpdate[joint] = jointUpdate[joint] - taskCorrection[joint];
  }
  return true;
}

inline bool validJointLimits(const JointLimits& limits) {
  for (const JointLimitRange& limit : limits) {
    if (!std::isfinite(limit.minRadians) ||
        !std::isfinite(limit.maxRadians) ||
        !(limit.minRadians < limit.maxRadians)) {
      return false;
    }
  }
  return true;
}

inline JointAngles jointLimitRepulsion(const JointAngles& q,
                                      const JointLimits& limits) {
  constexpr float kLimitMarginFraction = 0.10f;
  constexpr float kLimitRepulsionGain = kPi / 200.0f;
  JointAngles repulsion{};
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    const float lower = limits[joint].minRadians;
    const float upper = limits[joint].maxRadians;
    const float margin = (upper - lower) * kLimitMarginFraction;
    const float lowerDistance = q[joint] - lower;
    const float upperDistance = upper - q[joint];

    if (lowerDistance < margin) {
      const float proximity = (margin - lowerDistance) / margin;
      repulsion[joint] += kLimitRepulsionGain * proximity * proximity;
    }
    if (upperDistance < margin) {
      const float proximity = (margin - upperDistance) / margin;
      repulsion[joint] -= kLimitRepulsionGain * proximity * proximity;
    }
  }
  return repulsion;
}

inline bool pointOnSegment(const Vec3& start, const Vec3& end,
                           std::size_t sample, std::size_t divisions,
                           Vec3& point) {
  if (divisions < 2 || sample == 0 || sample >= divisions) {
    return false;
  }
  const float fraction = static_cast<float>(sample) /
                         static_cast<float>(divisions - 1);
  point = add(start, scale(subtract(end, start), fraction));
  return true;
}

inline bool closestPointsOnSegments(const Vec3& startA, const Vec3& endA,
                                    const Vec3& startB, const Vec3& endB,
                                    float& fractionA, float& fractionB,
                                    Vec3& pointA, Vec3& pointB) {
  constexpr float kDegenerateLengthSquared = 1.0e-12f;
  const Vec3 directionA = subtract(endA, startA);
  const Vec3 directionB = subtract(endB, startB);
  const Vec3 offset = subtract(startA, startB);
  const float lengthASquared = dot(directionA, directionA);
  const float lengthBSquared = dot(directionB, directionB);
  const float projectionA = dot(directionA, offset);
  const float projectionB = dot(directionB, offset);

  if (lengthASquared <= kDegenerateLengthSquared &&
      lengthBSquared <= kDegenerateLengthSquared) {
    fractionA = 0.0f;
    fractionB = 0.0f;
  } else if (lengthASquared <= kDegenerateLengthSquared) {
    fractionA = 0.0f;
    fractionB = clampToRange(projectionB / lengthBSquared, 0.0f, 1.0f);
  } else if (lengthBSquared <= kDegenerateLengthSquared) {
    fractionB = 0.0f;
    fractionA = clampToRange(-projectionA / lengthASquared, 0.0f, 1.0f);
  } else {
    const float directionDot = dot(directionA, directionB);
    const float denominator =
        lengthASquared * lengthBSquared - directionDot * directionDot;
    fractionA = denominator > kDegenerateLengthSquared
                    ? clampToRange((directionDot * projectionB -
                                    projectionA * lengthBSquared) /
                                       denominator,
                                   0.0f, 1.0f)
                    : 0.0f;
    fractionB = (directionDot * fractionA + projectionB) / lengthBSquared;
    if (fractionB < 0.0f) {
      fractionB = 0.0f;
      fractionA = clampToRange(-projectionA / lengthASquared, 0.0f, 1.0f);
    } else if (fractionB > 1.0f) {
      fractionB = 1.0f;
      fractionA = clampToRange((directionDot - projectionA) / lengthASquared,
                               0.0f, 1.0f);
    }
  }

  pointA = add(startA, scale(directionA, fractionA));
  pointB = add(startB, scale(directionB, fractionB));
  return true;
}

constexpr std::size_t kNonAdjacentSelfCollisionPairCount =
    (kJointCount - 1) * (kJointCount - 2) / 2;
using SelfCollisionDistances =
    std::array<float, kNonAdjacentSelfCollisionPairCount>;

constexpr float kZeroLengthSquared = 1.0e-8f;

inline bool hasPhysicalCenterline(
    const std::array<Vec3, kJointCount + 1>& origins, std::size_t link) {
  const Vec3 direction = subtract(origins[link + 1], origins[link]);
  return dot(direction, direction) > kZeroLengthSquared;
}

// Links separated only by zero-length DH rows meet at the same joint, so they
// are adjacent and are not checked against each other.
inline bool linksShareJoint(const std::array<Vec3, kJointCount + 1>& origins,
                            std::size_t linkA, std::size_t linkB) {
  for (std::size_t link = linkA + 1; link < linkB; ++link) {
    if (hasPhysicalCenterline(origins, link)) {
      return false;
    }
  }
  return true;
}

inline bool shouldSkipSelfCollisionPair(
    const std::array<Vec3, kJointCount + 1>& origins, std::size_t linkA,
    std::size_t linkB) {
  // A zero-length DH row has no physical link centerline to collide.
  return !hasPhysicalCenterline(origins, linkA) ||
         !hasPhysicalCenterline(origins, linkB) ||
         linksShareJoint(origins, linkA, linkB);
}

inline bool nonAdjacentLinkDistances(const JointAngles& q,
                                     SelfCollisionDistances& distances) {
  std::array<Vec3, kJointCount + 1> frameOrigins{};
  for (std::size_t frame = 1; frame <= kJointCount; ++frame) {
    Mat4 transform{};
    if (!forwardKinematics(kRobotDh, q, transform, frame)) {
      return false;
    }
    frameOrigins[frame] = endPosition(transform);
  }

  std::size_t pairIndex = 0;
  for (std::size_t linkA = 0; linkA < kJointCount; ++linkA) {
    for (std::size_t linkB = linkA + 2; linkB < kJointCount; ++linkB) {
      if (shouldSkipSelfCollisionPair(frameOrigins, linkA, linkB)) {
        distances[pairIndex++] = std::numeric_limits<float>::infinity();
        continue;
      }
      float fractionA = 0.0f;
      float fractionB = 0.0f;
      Vec3 pointA{};
      Vec3 pointB{};
      closestPointsOnSegments(frameOrigins[linkA], frameOrigins[linkA + 1],
                              frameOrigins[linkB], frameOrigins[linkB + 1],
                              fractionA, fractionB, pointA, pointB);
      distances[pairIndex++] = norm(subtract(pointA, pointB));
    }
  }
  return pairIndex == distances.size();
}

inline bool respectsSelfCollisionHardStops(
    const SelfCollisionDistances& candidate,
    const SelfCollisionDistances& current, float clearance) {
  constexpr float kDistanceRoundoffTolerance = 1.0e-5f;
  for (std::size_t pair = 0; pair < candidate.size(); ++pair) {
    // A valid pose cannot cross the hard clearance. If a start pose is already
    // inside it, allow only steps that do not worsen that pair's separation.
    const float requiredDistance =
        current[pair] >= clearance ? clearance : current[pair];
    if (candidate[pair] + kDistanceRoundoffTolerance < requiredDistance) {
      return false;
    }
  }
  return true;
}

inline bool selfCollisionStepPathIsSafe(
    const JointAngles& currentQ, const JointAngles& proposedQ,
    const SelfCollisionDistances& current, float clearance, float fraction) {
  // Check the swept joint-space segment, not only its endpoint. Planner joint
  // steps are already capped at about 0.9 degrees; four subdivisions give a
  // finer clearance check while keeping Teensy computation bounded.
  constexpr std::size_t kSweptStepSamples = 4;
  for (std::size_t sample = 1; sample <= kSweptStepSamples; ++sample) {
    const float sampleFraction =
        fraction * static_cast<float>(sample) / kSweptStepSamples;
    JointAngles trial{};
    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      trial[joint] = currentQ[joint] +
                     sampleFraction * (proposedQ[joint] - currentQ[joint]);
    }
    SelfCollisionDistances trialDistances{};
    if (!nonAdjacentLinkDistances(trial, trialDistances) ||
        !respectsSelfCollisionHardStops(trialDistances, current, clearance)) {
      return false;
    }
  }
  return true;
}

inline bool constrainSelfCollisionStep(const JointAngles& currentQ,
                                       const JointAngles& proposedQ,
                                       const SelfCollisionDistances& current,
                                       float clearance,
                                       JointAngles& constrainedQ) {
  if (selfCollisionStepPathIsSafe(currentQ, proposedQ, current, clearance,
                                  1.0f)) {
    constrainedQ = proposedQ;
    return true;
  }

  // Backtrack the small joint update to the furthest state that respects all
  // pairwise hard stops. The planner step cap keeps this interpolation local.
  float safeFraction = 0.0f;
  float unsafeFraction = 1.0f;
  constexpr std::size_t kBacktrackingIterations = 10;
  for (std::size_t iteration = 0; iteration < kBacktrackingIterations;
       ++iteration) {
    const float fraction = 0.5f * (safeFraction + unsafeFraction);
    if (selfCollisionStepPathIsSafe(currentQ, proposedQ, current, clearance,
                                    fraction)) {
      safeFraction = fraction;
    } else {
      unsafeFraction = fraction;
    }
  }

  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    constrainedQ[joint] = currentQ[joint] +
                          safeFraction * (proposedQ[joint] - currentQ[joint]);
  }
  return true;
}

inline bool linkPointJacobian(const Vec3& point, const JointAngles& q,
                              std::size_t linkIndex,
                              PositionJacobian& jacobian) {
  if (linkIndex >= kJointCount) {
    return false;
  }

  std::array<Vec3, kJointCount> origins{};
  std::array<Vec3, kJointCount> axes{};
  Mat4 transform = identityTransform();
  for (std::size_t joint = 0; joint <= linkIndex; ++joint) {
    origins[joint] = endPosition(transform);
    axes[joint] = {transform.value[0][2], transform.value[1][2],
                   transform.value[2][2]};
    transform = multiply(transform, dhTransform(kRobotDh[joint], q[joint]));
  }

  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    jacobian[0][joint] = 0.0f;
    jacobian[1][joint] = 0.0f;
    jacobian[2][joint] = 0.0f;
  }
  for (std::size_t joint = 0; joint <= linkIndex; ++joint) {
    const Vec3 column = cross(axes[joint], subtract(point, origins[joint]));
    jacobian[0][joint] = column.x;
    jacobian[1][joint] = column.y;
    jacobian[2][joint] = column.z;
  }
  return true;
}

inline Vec3 fallbackSeparationDirection(const Vec3& directionA,
                                        const Vec3& directionB) {
  Vec3 direction = cross(directionA, directionB);
  if (norm(direction) < 1.0e-7f) {
    const Vec3 reference = std::fabs(directionA.x) < 0.9f
                               ? Vec3{1.0f, 0.0f, 0.0f}
                               : Vec3{0.0f, 1.0f, 0.0f};
    direction = cross(directionA, reference);
  }
  float magnitude = norm(direction);
  if (magnitude < 1.0e-7f) {
    return {0.0f, 0.0f, 1.0f};
  }
  return scale(direction, 1.0f / magnitude);
}

inline bool totalSelfCollisionRepulsion(const JointAngles& q,
                                        JointAngles& total,
                                        float& minimumDistance,
                                        PlannerStatus& failure) {
  std::array<Vec3, kJointCount + 1> frameOrigins{};
  for (std::size_t frame = 1; frame <= kJointCount; ++frame) {
    Mat4 transform{};
    if (!forwardKinematics(kRobotDh, q, transform, frame)) {
      failure = PlannerStatus::InvalidInput;
      return false;
    }
    frameOrigins[frame] = endPosition(transform);
  }

  total.fill(0.0f);
  minimumDistance = std::numeric_limits<float>::infinity();
  constexpr float kRepulsionGain = 0.2f;
  constexpr float kRepulsionDamping = 0.05f;
  // Link i is the segment between frameOrigins[i] and frameOrigins[i + 1].
  // Adjacent segments share a joint and are excluded from self-collision tests.
  for (std::size_t linkA = 0; linkA < kJointCount; ++linkA) {
    for (std::size_t linkB = linkA + 2; linkB < kJointCount; ++linkB) {
      if (shouldSkipSelfCollisionPair(frameOrigins, linkA, linkB)) {
        continue;
      }
      float fractionA = 0.0f;
      float fractionB = 0.0f;
      Vec3 pointA{};
      Vec3 pointB{};
      const Vec3 startA = frameOrigins[linkA];
      const Vec3 endA = frameOrigins[linkA + 1];
      const Vec3 startB = frameOrigins[linkB];
      const Vec3 endB = frameOrigins[linkB + 1];
      closestPointsOnSegments(startA, endA, startB, endB, fractionA,
                              fractionB, pointA, pointB);

      Vec3 separation = subtract(pointA, pointB);
      const float distance = norm(separation);
      minimumDistance = std::fmin(minimumDistance, distance);
      const float clearance = selfCollisionClearanceModelUnits();
      const float repulsionMargin = millimetersToModelUnits(
          kLinkSelfCollisionRepulsionMarginMillimeters);
      const float repulsionStart = clearance + repulsionMargin;
      if (distance >= repulsionStart) {
        continue;
      }
      if (distance < 1.0e-7f) {
        separation = fallbackSeparationDirection(subtract(endA, startA),
                                                 subtract(endB, startB));
      } else {
        separation = scale(separation, 1.0f / distance);
      }
      const float magnitude = (repulsionStart - distance) / repulsionMargin;
      const Vec3 repulsion = scale(separation, magnitude);

      PositionJacobian jacobianA{};
      PositionJacobian jacobianB{};
      if (!linkPointJacobian(pointA, q, linkA, jacobianA) ||
          !linkPointJacobian(pointB, q, linkB, jacobianB)) {
        failure = PlannerStatus::InvalidInput;
        return false;
      }
      PositionJacobian relativeJacobian{};
      for (std::size_t axis = 0; axis < 3; ++axis) {
        for (std::size_t joint = 0; joint < kJointCount; ++joint) {
          relativeJacobian[axis][joint] =
              jacobianA[axis][joint] - jacobianB[axis][joint];
        }
      }
      JointAngles update{};
      if (!dampedJacobianUpdate(relativeJacobian,
                                scale(repulsion, kRepulsionGain),
                                kRepulsionDamping, update)) {
        failure = PlannerStatus::SingularSystem;
        return false;
      }
      for (std::size_t joint = 0; joint < kJointCount; ++joint) {
        total[joint] += update[joint];
      }
    }
  }
  return true;
}

inline bool obstacleRepulsion(const Vec3& point, const Vec3& obstacle,
                              float radius, float buffer, Vec3& repulsion) {
  const Vec3 away = subtract(point, obstacle);
  const float distance = norm(away);
  if (distance < 1.0e-7f) {
    return false;
  }
  const float surfaceDistance = distance - radius;
  if (surfaceDistance >= buffer) {
    repulsion = {0.0f, 0.0f, 0.0f};
    return true;
  }
  const float magnitude = (buffer - surfaceDistance) / buffer;
  repulsion = scale(away, magnitude / distance);
  return true;
}

inline bool pointJacobian34(const Vec3& point, const JointAngles& q,
                            PositionJacobianFor<3>& jacobian) {
  const Vec3 reference{0.0f, 0.0f, 4.0f};
  const float distance = norm(subtract(point, reference));
  const DhRows<3> intermediateDh{{
      {kPi / 2.0f, 4.0f, 0.0f, -kPi / 2.0f},
      {5.0f * kPi / 6.0f, 0.0f, 0.0f, kPi / 2.0f},
      {0.0f, distance, 0.0f, kPi / 2.0f},
  }};
  const JointVector<3> intermediateQ{{q[0], q[1], q[2]}};
  return positionJacobian(intermediateDh, intermediateQ, jacobian);
}

inline bool pointJacobian4End(const Vec3& point, const JointAngles& q,
                              PositionJacobianFor<4>& jacobian) {
  Mat4 joint4Frame{};
  if (!forwardKinematics(kRobotDh, q, joint4Frame, 3)) {
    return false;
  }
  const float distance = norm(subtract(point, endPosition(joint4Frame)));
  const DhRows<4> intermediateDh{{
      {kPi / 2.0f, 4.0f, 0.0f, -kPi / 2.0f},
      {5.0f * kPi / 6.0f, 0.0f, 0.0f, kPi / 2.0f},
      {0.0f, 4.0f, 0.0f, kPi / 2.0f},
      {5.0f * kPi / 6.0f, 0.0f, distance, -kPi / 2.0f},
  }};
  return positionJacobian(intermediateDh, q, jacobian);
}

inline bool accumulateRepulsion(const PositionJacobianFor<3>& jacobian,
                                const Vec3& repulsion, float damping,
                                JointAngles& total) {
  JointVector<3> update{};
  if (!dampedJacobianUpdate(jacobian, scale(repulsion, 0.2f), damping,
                            update)) {
    return false;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    total[i] += update[i];
  }
  return true;
}

inline bool accumulateRepulsion(const PositionJacobianFor<4>& jacobian,
                                const Vec3& repulsion, float damping,
                                JointAngles& total) {
  JointAngles update{};
  if (!dampedJacobianUpdate(jacobian, scale(repulsion, 0.2f), damping,
                            update)) {
    return false;
  }
  for (std::size_t i = 0; i < kJointCount; ++i) {
    total[i] += update[i];
  }
  return true;
}

inline bool addSegmentRepulsion(const Vec3& start, const Vec3& end,
                                std::size_t divisions,
                                std::size_t linkIndex,
                                const JointAngles& q, const PlannerInput& input,
                                JointAngles& total, PlannerStatus& failure) {
  constexpr float kBuffer = 0.2f;
  for (std::size_t sample = 1; sample < divisions; ++sample) {
    Vec3 point{};
    pointOnSegment(start, end, sample, divisions, point);
    if (norm(subtract(point, input.obstacle)) >
        input.obstacleRadius + kBuffer) {
      continue;
    }

    Vec3 repulsion{};
    if (!obstacleRepulsion(point, input.obstacle, input.obstacleRadius,
                           kBuffer, repulsion)) {
      failure = PlannerStatus::ObstacleCoincidence;
      return false;
    }
    if (linkIndex <= 1) {
      PositionJacobian jacobian{};
      JointAngles update{};
      if (!linkPointJacobian(point, q, linkIndex, jacobian) ||
          !dampedJacobianUpdate(jacobian, scale(repulsion, 0.2f), 0.05f,
                                update)) {
        failure = PlannerStatus::SingularSystem;
        return false;
      }
      for (std::size_t joint = 0; joint < kJointCount; ++joint) {
        total[joint] += update[joint];
      }
    } else if (linkIndex == 2) {
      PositionJacobianFor<3> jacobian{};
      if (!pointJacobian34(point, q, jacobian) ||
          !accumulateRepulsion(jacobian, repulsion, 0.05f, total)) {
        failure = PlannerStatus::SingularSystem;
        return false;
      }
    } else {
      PositionJacobianFor<4> jacobian{};
      if (!pointJacobian4End(point, q, jacobian) ||
          !accumulateRepulsion(jacobian, repulsion, 0.05f, total)) {
        failure = PlannerStatus::SingularSystem;
        return false;
      }
    }
  }
  return true;
}

inline bool totalObstacleRepulsion(const JointAngles& q,
                                   const PlannerInput& input,
                                   JointAngles& total,
                                   PlannerStatus& failure) {
  Mat4 frame1{};
  Mat4 frame2{};
  Mat4 frame3{};
  Mat4 frame4{};
  if (!forwardKinematics(kRobotDh, q, frame1, 1) ||
      !forwardKinematics(kRobotDh, q, frame2, 2) ||
      !forwardKinematics(kRobotDh, q, frame3, 3) ||
      !forwardKinematics(kRobotDh, q, frame4, 4)) {
    return false;
  }

  total.fill(0.0f);
  // The second DH row has zero translation. Check the three modeled physical
  // segments: base-to-frame1, frame2-to-frame3, and frame3-to-frame4.
  return addSegmentRepulsion({0.0f, 0.0f, 0.0f}, endPosition(frame1), 20,
                             0, q, input, total, failure) &&
         addSegmentRepulsion(endPosition(frame2), endPosition(frame3), 20,
                             2, q, input, total, failure) &&
         addSegmentRepulsion(endPosition(frame3), endPosition(frame4), 10,
                             3, q, input, total, failure);
}

inline bool positionError(const JointAngles& q, const Vec3& target,
                          Vec3& error) {
  Mat4 transform{};
  if (!forwardKinematics(kRobotDh, q, transform)) {
    return false;
  }
  error = subtract(target, endPosition(transform));
  return true;
}

inline bool computeRobotPath(const PlannerInput& input,
                             PlannerResult& result) {
  result.pathLength = 0;
  result.iterations = 0;
  result.finalPositionError = 0.0f;
  result.status = PlannerStatus::NotRun;
  bool valid = isFinite(input.goal) && isFinite(input.obstacle) &&
               std::isfinite(input.obstacleRadius) &&
               input.obstacleRadius >= 0.0f &&
               validJointLimits(input.jointLimits);
  for (std::size_t joint = 0; joint < kJointCount; ++joint) {
    valid = valid && std::isfinite(input.initialQ[joint]);
    if (valid &&
        (input.initialQ[joint] < input.jointLimits[joint].minRadians ||
         input.initialQ[joint] > input.jointLimits[joint].maxRadians)) {
      result.status = PlannerStatus::JointLimitViolation;
      return false;
    }
  }
  if (!valid) {
    result.status = PlannerStatus::InvalidInput;
    return false;
  }

  JointAngles q = input.initialQ;
  if (result.pathLength >= kMaxPathPoints) {
    result.status = PlannerStatus::InvalidInput;
    return false;
  }
  result.path[result.pathLength++] = q;

  Vec3 error{};
  if (!positionError(q, input.goal, error)) {
    result.status = PlannerStatus::InvalidInput;
    return false;
  }

  // Preserve the Python planner's small escape step for the aligned x/y case.
  Mat4 startTransform{};
  forwardKinematics(kRobotDh, q, startTransform);
  const Vec3 startPosition = endPosition(startTransform);
  if (std::fabs(input.obstacle.x - input.goal.x) <= 0.1f &&
      std::fabs(input.obstacle.y - input.goal.y) <= 0.1f &&
      std::fabs(startPosition.x - input.goal.x) <= 0.1f &&
      std::fabs(startPosition.y - input.goal.y) <= 0.1f) {
    q[0] = clampToRange(q[0] + 0.1f, input.jointLimits[0].minRadians,
                        input.jointLimits[0].maxRadians);
    result.path[result.pathLength++] = q;
    if (!positionError(q, input.goal, error)) {
      result.status = PlannerStatus::InvalidInput;
      return false;
    }
  }

  JointAngles selfCollisionRepulsion{};
  float minimumSelfDistance = 0.0f;
  PlannerStatus selfCollisionFailure = PlannerStatus::NotRun;
  if (!totalSelfCollisionRepulsion(q, selfCollisionRepulsion,
                                   minimumSelfDistance,
                                   selfCollisionFailure)) {
    result.status = selfCollisionFailure;
    return false;
  }

  // Stop when the modeled endpoint is within 4 mm of the target.
  constexpr float kGoalToleranceMillimeters = 4.0f;
  constexpr float kTolerance =
      kGoalToleranceMillimeters / kMillimetersPerModelUnit;
  constexpr float kAttractionGain = 0.03f;
  constexpr float kAttractionDamping = 0.1f;
  constexpr float kJointStepLimit = kPi / 200.0f;

  while ((norm(error) > kTolerance ||
          minimumSelfDistance < selfCollisionClearanceModelUnits()) &&
         result.iterations < kMaxPlannerIterations) {
    PositionJacobian jacobian{};
    if (!positionJacobian(kRobotDh, q, jacobian)) {
      result.status = PlannerStatus::InvalidInput;
      return false;
    }

    JointAngles attraction{};
    if (!dampedJacobianUpdate(jacobian, scale(error, kAttractionGain),
                              kAttractionDamping, attraction)) {
      result.status = PlannerStatus::SingularSystem;
      return false;
    }

    JointAngles repulsion{};
    PlannerStatus repulsionFailure = PlannerStatus::NotRun;
    if (!totalObstacleRepulsion(q, input, repulsion, repulsionFailure)) {
      result.status = repulsionFailure;
      return false;
    }

    if (!totalSelfCollisionRepulsion(q, selfCollisionRepulsion,
                                     minimumSelfDistance,
                                     selfCollisionFailure)) {
      result.status = selfCollisionFailure;
      return false;
    }

    JointAngles limitRepulsion = jointLimitRepulsion(q, input.jointLimits);
    JointAngles projectedLimitRepulsion{};
    if (!projectJointUpdateIntoNullspace(jacobian, limitRepulsion,
                                         kAttractionDamping,
                                         projectedLimitRepulsion)) {
      result.status = PlannerStatus::SingularSystem;
      return false;
    }

    SelfCollisionDistances currentPairDistances{};
    if (!nonAdjacentLinkDistances(q, currentPairDistances)) {
      result.status = PlannerStatus::InvalidInput;
      return false;
    }

    const JointAngles previous = q;
    JointAngles proposed = q;
    for (std::size_t i = 0; i < kJointCount; ++i) {
      proposed[i] += attraction[i] + repulsion[i] + selfCollisionRepulsion[i] +
                     projectedLimitRepulsion[i];
      const float change = proposed[i] - previous[i];
      if (std::fabs(change) >= kJointStepLimit) {
        proposed[i] = previous[i] + (change < 0.0f ? -kJointStepLimit
                                                    : kJointStepLimit);
      }
      proposed[i] = clampToRange(proposed[i], input.jointLimits[i].minRadians,
                                 input.jointLimits[i].maxRadians);
    }
    if (!constrainSelfCollisionStep(previous, proposed, currentPairDistances,
                                    selfCollisionClearanceModelUnits(), q)) {
      result.status = PlannerStatus::InvalidInput;
      return false;
    }

    if (result.pathLength >= kMaxPathPoints) {
      result.status = PlannerStatus::InvalidInput;
      return false;
    }
    result.path[result.pathLength++] = q;
    ++result.iterations;

    if (!positionError(q, input.goal, error)) {
      result.status = PlannerStatus::InvalidInput;
      return false;
    }
    if (!totalSelfCollisionRepulsion(q, selfCollisionRepulsion,
                                     minimumSelfDistance,
                                     selfCollisionFailure)) {
      result.status = selfCollisionFailure;
      return false;
    }
  }

  result.finalPositionError = norm(error);
  if (result.finalPositionError <= kTolerance &&
      minimumSelfDistance < selfCollisionClearanceModelUnits()) {
    result.status = PlannerStatus::SelfCollisionUnresolved;
    return false;
  }
  if (result.finalPositionError <= kTolerance) {
    result.status = PlannerStatus::Converged;
    return true;
  }
  result.status = PlannerStatus::MaxIterations;
  return false;
}

}  // namespace shy_guy
