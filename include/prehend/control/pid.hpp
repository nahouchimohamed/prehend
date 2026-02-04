#pragma once

#include "prehend/math/math.hpp"

namespace prehend {
namespace control {

struct PidGains {
  double kp = 0.0;
  double ki = 0.0;
  double kd = 0.0;
  double i_limit = 1e9;
  double d_filter = 0.1;  // low-pass on measurement derivative, 0..1
};

class Pid {
 public:
  explicit Pid(PidGains g = {}) : g_(g) {}

  double step(double ref, double meas, double dt) {
    const double err = ref - meas;
    i_ = math::clamp(i_ + err * dt, -g_.i_limit, g_.i_limit);
    const double d_meas = dt > 0.0 ? (meas - prev_meas_) / dt : 0.0;
    d_ = g_.d_filter * d_meas + (1.0 - g_.d_filter) * d_;
    prev_meas_ = meas;
    return g_.kp * err + g_.ki * i_ - g_.kd * d_;
  }

  void reset() {
    i_ = 0.0;
    d_ = 0.0;
    prev_meas_ = 0.0;
  }

 private:
  PidGains g_;
  double i_ = 0.0;
  double d_ = 0.0;
  double prev_meas_ = 0.0;
};

}  // namespace control
}  // namespace prehend
