#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace prehend {
namespace trajectory {

struct Trapezoid {
  double distance = 0.0;
  double vmax = 0.0;
  double amax = 0.0;
  double ta = 0.0;  // accel / decel time
  double tc = 0.0;  // cruise time
  double T = 0.0;
  double vpeak = 0.0;

  static Trapezoid make(double distance, double vmax, double amax) {
    Trapezoid p;
    p.distance = std::fabs(distance);
    p.vmax = std::fabs(vmax);
    p.amax = std::fabs(amax);
    if (p.distance == 0.0 || p.vmax == 0.0 || p.amax == 0.0) {
      return p;
    }
    if (p.distance <= p.vmax * p.vmax / p.amax) {
      p.ta = std::sqrt(p.distance / p.amax);
      p.tc = 0.0;
      p.vpeak = p.amax * p.ta;
      p.T = 2.0 * p.ta;
    } else {
      p.ta = p.vmax / p.amax;
      p.tc = (p.distance - p.vmax * p.vmax / p.amax) / p.vmax;
      p.vpeak = p.vmax;
      p.T = 2.0 * p.ta + p.tc;
    }
    return p;
  }

  double s(double t) const {
    if (T <= 0.0) {
      return distance;
    }
    t = std::clamp(t, 0.0, T);
    if (t < ta) {
      return 0.5 * amax * t * t;
    }
    if (t < ta + tc) {
      return 0.5 * amax * ta * ta + vpeak * (t - ta);
    }
    const double td = T - t;
    return distance - 0.5 * amax * td * td;
  }

  double v(double t) const {
    if (T <= 0.0) {
      return 0.0;
    }
    t = std::clamp(t, 0.0, T);
    if (t < ta) {
      return amax * t;
    }
    if (t < ta + tc) {
      return vpeak;
    }
    return amax * (T - t);
  }

  double a(double t) const {
    if (T <= 0.0) {
      return 0.0;
    }
    t = std::clamp(t, 0.0, T);
    if (t < ta) {
      return amax;
    }
    if (t < ta + tc) {
      return 0.0;
    }
    return -amax;
  }
};

}  // namespace trajectory
}  // namespace prehend
