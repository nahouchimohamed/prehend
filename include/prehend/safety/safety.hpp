#pragma once

#include "prehend/math/math.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace prehend {
namespace safety {

inline double joint_limit_scale(double q, double qmin, double qmax, double margin) {
  const double dist = std::min(q - qmin, qmax - q);
  return math::clamp(dist / margin, 0.1, 1.0);
}

inline double tcp_speed(const std::array<double, 2>& J_row0, const std::array<double, 2>& J_row1,
                        double qd1, double qd2, double zd) {
  const double vx = J_row0[0] * qd1 + J_row0[1] * qd2;
  const double vy = J_row1[0] * qd1 + J_row1[1] * qd2;
  return std::hypot(vx, vy, zd);
}

enum class StopCategory { Stop0, Stop1, Stop2 };

struct StopController {
  StopCategory category = StopCategory::Stop2;
  double amax = 2.0;
  double qd = 0.0;
  bool torque_off = false;
  bool done = false;

  void begin(StopCategory c, double qd0, double amax_) {
    category = c;
    qd = qd0;
    amax = amax_;
    torque_off = false;
    done = false;
    if (category == StopCategory::Stop0) {
      torque_off = true;
      qd = 0.0;
      done = true;
    }
  }

  // returns commanded velocity after dt; integrates ramp for Stop1/2
  double step(double dt) {
    if (done) return 0.0;
    if (category == StopCategory::Stop0) return 0.0;
    const double sign = qd >= 0.0 ? 1.0 : -1.0;
    const double step_v = amax * dt;
    if (std::fabs(qd) <= step_v) {
      qd = 0.0;
      done = true;
      if (category == StopCategory::Stop1) torque_off = true;
      return 0.0;
    }
    qd -= sign * step_v;
    return qd;
  }
};

}  // namespace safety
}  // namespace prehend
