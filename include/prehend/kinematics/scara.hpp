#pragma once

#include "prehend/math/math.hpp"

#include <cmath>
#include <optional>

namespace prehend {
namespace kinematics {

struct ArmLengths {
  double l1 = 0.325;
  double l2 = 0.275;
};

struct Joints {
  double t1 = 0.0;  // rad
  double t2 = 0.0;
  double z = 0.0;   // m
  double t4 = 0.0;  // rad
};

struct Pose {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

enum class Elbow { Left, Right };

inline Pose fk(const Joints& q, const ArmLengths& L = {}) {
  using math::kPi;
  const double c1 = std::cos(q.t1);
  const double s1 = std::sin(q.t1);
  const double c12 = std::cos(q.t1 + q.t2);
  const double s12 = std::sin(q.t1 + q.t2);
  return {L.l1 * c1 + L.l2 * c12, L.l1 * s1 + L.l2 * s12, q.z, math::wrap_pi(q.t1 + q.t2 + q.t4)};
}

}  // namespace kinematics
}  // namespace prehend
