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
  double t1 = 0.0;
  double t2 = 0.0;
  double z = 0.0;
  double t4 = 0.0;
};

struct Pose {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

enum class Elbow { Left, Right };

inline Pose fk(const Joints& q, const ArmLengths& L = {}) {
  const double c1 = std::cos(q.t1);
  const double s1 = std::sin(q.t1);
  const double c12 = std::cos(q.t1 + q.t2);
  const double s12 = std::sin(q.t1 + q.t2);
  return {L.l1 * c1 + L.l2 * c12, L.l1 * s1 + L.l2 * s12, q.z, math::wrap_pi(q.t1 + q.t2 + q.t4)};
}

inline std::optional<Joints> ik(const Pose& p, Elbow elbow, const ArmLengths& L = {}) {
  const double r2 = p.x * p.x + p.y * p.y;
  const double cos_t2 = (r2 - L.l1 * L.l1 - L.l2 * L.l2) / (2.0 * L.l1 * L.l2);
  if (std::fabs(cos_t2) > 1.0 + 1e-9) {
    return std::nullopt;
  }
  const double c2 = math::clamp(cos_t2, -1.0, 1.0);
  const double sign = elbow == Elbow::Left ? 1.0 : -1.0;
  const double t2 = sign * std::acos(c2);
  const double t1 =
      std::atan2(p.y, p.x) - std::atan2(L.l2 * std::sin(t2), L.l1 + L.l2 * std::cos(t2));
  const double t4 = math::wrap_pi(p.yaw - t1 - t2);
  return Joints{math::wrap_pi(t1), t2, p.z, t4};
}

}  // namespace kinematics
}  // namespace prehend
