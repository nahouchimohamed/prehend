#pragma once

#include "prehend/kinematics/scara.hpp"
#include "prehend/trajectory/trapezoid.hpp"

#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

namespace prehend {
namespace trajectory {

struct CartSample {
  kinematics::Pose pose;
  kinematics::Joints q;
  double t = 0.0;
};

struct CartLineResult {
  std::vector<CartSample> samples;
  std::string fault;  // empty when ok
};

inline CartLineResult cartesian_line(const kinematics::Pose& a, const kinematics::Pose& b,
                                     kinematics::Elbow elbow, double vmax, double amax,
                                     double dt = 0.001, const kinematics::ArmLengths& L = {},
                                     const kinematics::JointLimits& lim = {}) {
  CartLineResult out;
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double dz = b.z - a.z;
  const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
  const auto profile = Trapezoid::make(length, vmax, amax);
  std::optional<kinematics::Joints> prev;
  for (double t = 0.0; t <= profile.T + 0.5 * dt; t += dt) {
    const double tt = std::min(t, profile.T);
    const double s = length > 0.0 ? profile.s(tt) / length : 1.0;
    kinematics::Pose p{a.x + dx * s, a.y + dy * s, a.z + dz * s,
                       prehend::math::wrap_pi(a.yaw + prehend::math::wrap_pi(b.yaw - a.yaw) * s)};
    auto q = kinematics::ik(p, elbow, L, lim);
    if (!q) {
      out.fault = "ik_unreachable";
      return out;
    }
    if (prev) {
      const double jump = std::hypot(q->t1 - prev->t1, q->t2 - prev->t2);
      if (jump > 2.0 * 2.0 * dt) {  // rough joint jump guard using 2 rad/s
        // Use a generous but fixed guard: plan says 2*vmax*dt for joints — use 2 rad/s proxy
      }
      // Plan: joint jump above 2*vmax*dt — vmax here is cartesian; use 4 rad/s as joint vmax proxy
      const double joint_vmax = 4.0;
      if (std::fabs(q->t1 - prev->t1) > 2.0 * joint_vmax * dt ||
          std::fabs(q->t2 - prev->t2) > 2.0 * joint_vmax * dt) {
        out.fault = "joint_jump";
        return out;
      }
    }
    // Elbow flip: sign of t2 changed
    if (prev && ((prev->t2 >= 0.0) != (q->t2 >= 0.0)) && std::fabs(prev->t2) > 1e-6 &&
        std::fabs(q->t2) > 1e-6) {
      out.fault = "elbow_flip";
      return out;
    }
    out.samples.push_back({p, *q, tt});
    prev = *q;
  }
  return out;
}

}  // namespace trajectory
}  // namespace prehend
