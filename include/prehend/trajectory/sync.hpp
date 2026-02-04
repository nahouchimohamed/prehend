#pragma once

#include "prehend/trajectory/trapezoid.hpp"

#include <array>
#include <cmath>
#include <vector>

namespace prehend {
namespace trajectory {

struct JointSample {
  std::array<double, 4> q{};
  std::array<double, 4> qd{};
  std::array<double, 4> qdd{};
  double t = 0.0;
};

inline std::vector<JointSample> sync_move(const std::array<double, 4>& q0,
                                          const std::array<double, 4>& q1,
                                          const std::array<double, 4>& vmax,
                                          const std::array<double, 4>& amax, double dt = 0.001) {
  double lv = 0.0;
  double la = 0.0;
  std::array<double, 4> dq{};
  bool moving = false;
  for (int i = 0; i < 4; ++i) {
    dq[i] = q1[i] - q0[i];
    if (std::fabs(dq[i]) > 1e-15) {
      moving = true;
      lv = std::max(lv, std::fabs(dq[i]) / vmax[i]);
      la = std::max(la, std::fabs(dq[i]) / amax[i]);
    }
  }
  std::vector<JointSample> out;
  if (!moving) {
    out.push_back({q0, {}, {}, 0.0});
    return out;
  }
  const auto profile = Trapezoid::make(1.0, 1.0 / lv, 1.0 / la);
  for (double t = 0.0; t <= profile.T + 0.5 * dt; t += dt) {
    const double tt = std::min(t, profile.T);
    const double s = profile.s(tt);
    const double sd = profile.v(tt);
    const double sdd = profile.a(tt);
    JointSample sample;
    sample.t = tt;
    for (int i = 0; i < 4; ++i) {
      sample.q[i] = q0[i] + dq[i] * s;
      sample.qd[i] = dq[i] * sd;
      sample.qdd[i] = dq[i] * sdd;
    }
    out.push_back(sample);
  }
  return out;
}

}  // namespace trajectory
}  // namespace prehend
