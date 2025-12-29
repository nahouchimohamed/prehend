#pragma once

#include "prehend/math/math.hpp"

#include <array>
#include <cmath>
#include <optional>
#include <vector>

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

struct JointLimits {
  double t1_min = -2.6;
  double t1_max = 2.6;
  double t2_min = -2.4;
  double t2_max = 2.4;
  double z_min = 0.0;
  double z_max = 0.25;
  double t4_min = -math::kPi;
  double t4_max = math::kPi;
};

inline Pose fk(const Joints& q, const ArmLengths& L = {}) {
  const double c1 = std::cos(q.t1);
  const double s1 = std::sin(q.t1);
  const double c12 = std::cos(q.t1 + q.t2);
  const double s12 = std::sin(q.t1 + q.t2);
  return {L.l1 * c1 + L.l2 * c12, L.l1 * s1 + L.l2 * s12, q.z, math::wrap_pi(q.t1 + q.t2 + q.t4)};
}

inline bool within_limits(const Joints& q, const JointLimits& lim = {}) {
  return q.t1 >= lim.t1_min && q.t1 <= lim.t1_max && q.t2 >= lim.t2_min && q.t2 <= lim.t2_max &&
         q.z >= lim.z_min && q.z <= lim.z_max && q.t4 >= lim.t4_min && q.t4 <= lim.t4_max;
}

inline std::optional<Joints> ik(const Pose& p, Elbow elbow, const ArmLengths& L = {},
                                const JointLimits& lim = {}) {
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
  const Joints q{math::wrap_pi(t1), t2, p.z, math::wrap_pi(p.yaw - t1 - t2)};
  if (!within_limits(q, lim)) {
    return std::nullopt;
  }
  return q;
}

inline double singularity_margin(const Joints& q) { return std::fabs(std::sin(q.t2)); }

inline double manipulability(const Joints& q, const ArmLengths& L = {}) {
  return std::fabs(L.l1 * L.l2 * std::sin(q.t2));
}

/** Planar Jacobian rows for (x, y) with respect to (t1, t2). */
inline std::array<std::array<double, 2>, 2> jacobian(const Joints& q, const ArmLengths& L = {}) {
  const double s1 = std::sin(q.t1);
  const double c1 = std::cos(q.t1);
  const double s12 = std::sin(q.t1 + q.t2);
  const double c12 = std::cos(q.t1 + q.t2);
  return {{{{-L.l1 * s1 - L.l2 * s12, -L.l2 * s12}}, {{L.l1 * c1 + L.l2 * c12, L.l2 * c12}}}};
}

struct ReachSample {
  double x = 0.0;
  double y = 0.0;
  bool left_ok = false;
  bool right_ok = false;
  double w_left = 0.0;
  double w_right = 0.0;
};


inline std::vector<ReachSample> sample_reachability(double step_m = 0.01, const ArmLengths& L = {},
                                                    const JointLimits& lim = {}) {
  std::vector<ReachSample> out;
  const double r_max = L.l1 + L.l2 + step_m;
  for (double x = -r_max; x <= r_max + 0.5 * step_m; x += step_m) {
    for (double y = -r_max; y <= r_max + 0.5 * step_m; y += step_m) {
      ReachSample s;
      s.x = x;
      s.y = y;
      const Pose p{x, y, 0.0, 0.0};
      if (const auto left = ik(p, Elbow::Left, L, lim)) {
        s.left_ok = true;
        s.w_left = manipulability(*left, L);
      }
      if (const auto right = ik(p, Elbow::Right, L, lim)) {
        s.right_ok = true;
        s.w_right = manipulability(*right, L);
      }
      if (s.left_ok || s.right_ok) {
        out.push_back(s);
      }
    }
  }
  return out;
}

}  // namespace kinematics
}  // namespace prehend