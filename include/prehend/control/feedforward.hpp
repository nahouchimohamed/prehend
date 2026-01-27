#pragma once
#include "prehend/control/pid.hpp"
namespace prehend { namespace control {
struct FeedforwardGains { double J = 0.05; double B = 0.1; };
inline double with_feedforward(Pid& pid, FeedforwardGains ff, double q_ref, double qd_ref,
                               double qdd_ref, double q_meas, double dt) {
  return pid.step(q_ref, q_meas, dt) + ff.J * qdd_ref + ff.B * qd_ref;
}
}}  // namespace
