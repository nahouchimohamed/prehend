#pragma once

#include "prehend/trajectory/trapezoid.hpp"

#include <cmath>
#include <vector>

namespace prehend {
namespace trajectory {

struct JerkLimited {
  Trapezoid base;
  int N = 1;
  double dt = 0.001;
  double T = 0.0;
  std::vector<double> v_smooth;

  static JerkLimited make(double distance, double vmax, double amax, double Tj, double dt = 0.001) {
    JerkLimited j;
    j.dt = dt;
    j.base = Trapezoid::make(distance, vmax, amax);
    j.N = std::max(1, static_cast<int>(std::lround(Tj / dt)));
    if (j.N * dt > j.base.ta && j.base.ta > 0.0) {
      j.N = std::max(1, static_cast<int>(j.base.ta / dt));
    }
    j.T = j.base.T + (j.N - 1) * dt;
    const int steps = static_cast<int>(std::lround(j.T / dt)) + 1;
    std::vector<double> raw(steps, 0.0);
    for (int k = 0; k < steps; ++k) {
      raw[k] = j.base.v(std::min(k * dt, j.base.T));
    }
    j.v_smooth.assign(steps, 0.0);
    for (int k = 0; k < steps; ++k) {
      double sum = 0.0;
      for (int i = 0; i < j.N; ++i) {
        const int idx = k - i;
        sum += idx >= 0 ? raw[idx] : 0.0;
      }
      j.v_smooth[k] = sum / j.N;
    }
    // rescale velocity so integrated distance matches
    double area = 0.0;
    for (double v : j.v_smooth) {
      area += v * dt;
    }
    if (area > 1e-12) {
      const double scale = distance / area;
      for (double& v : j.v_smooth) {
        v *= scale;
      }
    }
    return j;
  }

  double v(double t) const {
    if (v_smooth.empty()) {
      return 0.0;
    }
    int k = static_cast<int>(std::lround(t / dt));
    k = std::max(0, std::min(k, static_cast<int>(v_smooth.size()) - 1));
    return v_smooth[k];
  }

  double jerk_bound(double amax) const { return amax / (N * dt); }
};

}  // namespace trajectory
}  // namespace prehend
