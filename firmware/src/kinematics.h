#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace shy_guy {

constexpr std::size_t kJointCount = 4;

// Standard DH row order follows the Python library: [theta, d, a, alpha].
// Revolute joint values are added to thetaOffset and are expressed in radians.
struct DhRow {
  float thetaOffset;
  float d;
  float a;
  float alpha;
};

struct Vec3 {
  float x;
  float y;
  float z;
};

struct Mat4 {
  float value[4][4];
};

template <std::size_t N>
using JointVector = std::array<float, N>;
template <std::size_t N>
using DhRows = std::array<DhRow, N>;
template <std::size_t N>
using PositionJacobianFor = std::array<std::array<float, N>, 3>;

using JointAngles = JointVector<kJointCount>;
using DhTable = DhRows<kJointCount>;
using PositionJacobian = PositionJacobianFor<kJointCount>;

// Bounds are expressed in the robot's DH joint coordinates (radians), not
// directly in the servo shaft's electrical or mechanical angle coordinates.
struct JointLimitRange {
  float minRadians;
  float maxRadians;
};
using JointLimits = std::array<JointLimitRange, kJointCount>;

inline Mat4 identityTransform() {
  Mat4 result{};
  for (std::size_t i = 0; i < 4; ++i) {
    result.value[i][i] = 1.0f;
  }
  return result;
}

inline Mat4 multiply(const Mat4& lhs, const Mat4& rhs) {
  Mat4 result{};
  for (std::size_t row = 0; row < 4; ++row) {
    for (std::size_t col = 0; col < 4; ++col) {
      for (std::size_t k = 0; k < 4; ++k) {
        result.value[row][col] += lhs.value[row][k] * rhs.value[k][col];
      }
    }
  }
  return result;
}

inline Mat4 dhTransform(const DhRow& dh, float q) {
  const float theta = dh.thetaOffset + q;
  const float ct = std::cos(theta);
  const float st = std::sin(theta);
  const float ca = std::cos(dh.alpha);
  const float sa = std::sin(dh.alpha);

  Mat4 result{};
  result.value[0][0] = ct;
  result.value[0][1] = -st * ca;
  result.value[0][2] = st * sa;
  result.value[0][3] = dh.a * ct;
  result.value[1][0] = st;
  result.value[1][1] = ct * ca;
  result.value[1][2] = -ct * sa;
  result.value[1][3] = dh.a * st;
  result.value[2][0] = 0.0f;
  result.value[2][1] = sa;
  result.value[2][2] = ca;
  result.value[2][3] = dh.d;
  result.value[3][3] = 1.0f;
  return result;
}

template <std::size_t N>
inline bool forwardKinematics(const DhRows<N>& dh, const JointVector<N>& q,
                              Mat4& result, std::size_t endFrame = N) {
  if (endFrame > N) {
    return false;
  }
  result = identityTransform();
  for (std::size_t i = 0; i < endFrame; ++i) {
    result = multiply(result, dhTransform(dh[i], q[i]));
  }
  return true;
}

inline Vec3 endPosition(const Mat4& transform) {
  return {transform.value[0][3], transform.value[1][3],
          transform.value[2][3]};
}

inline Vec3 subtract(const Vec3& lhs, const Vec3& rhs) {
  return {lhs.x - rhs.x, lhs.y - rhs.y, lhs.z - rhs.z};
}

inline Vec3 cross(const Vec3& lhs, const Vec3& rhs) {
  return {lhs.y * rhs.z - lhs.z * rhs.y,
          lhs.z * rhs.x - lhs.x * rhs.z,
          lhs.x * rhs.y - lhs.y * rhs.x};
}

template <std::size_t N>
inline float armReach(const DhRows<N>& dh) {
  float reach = 0.0f;
  for (const DhRow& row : dh) {
    reach += std::sqrt(row.d * row.d + row.a * row.a);
  }
  return reach;
}

// Position-only geometric Jacobian, matching SerialArm.jacob(q)[:3, :]
// when the Python arm's base and tool transforms are identity.
template <std::size_t N>
inline bool positionJacobian(const DhRows<N>& dh, const JointVector<N>& q,
                             PositionJacobianFor<N>& jacobian) {
  std::array<Vec3, N> origins{};
  std::array<Vec3, N> axes{};
  Mat4 transform = identityTransform();

  for (std::size_t i = 0; i < N; ++i) {
    origins[i] = endPosition(transform);
    axes[i] = {transform.value[0][2], transform.value[1][2],
               transform.value[2][2]};
    transform = multiply(transform, dhTransform(dh[i], q[i]));
  }

  const Vec3 end = endPosition(transform);
  for (std::size_t joint = 0; joint < N; ++joint) {
    const Vec3 column = cross(axes[joint], subtract(end, origins[joint]));
    jacobian[0][joint] = column.x;
    jacobian[1][joint] = column.y;
    jacobian[2][joint] = column.z;
  }
  return true;
}

}  // namespace shy_guy
