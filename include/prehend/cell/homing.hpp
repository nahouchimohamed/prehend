#pragma once

#include "prehend/cell/fsm.hpp"
#include "prehend/sim_hal/sim_hal.hpp"

#include <cmath>

namespace prehend {
namespace cell {

struct HomingResult {
  bool ok = false;
  int ticks = 0;
};

inline HomingResult home_axes(sim_hal::SimHal& sim, CellFsm& fsm, int max_ticks = 20000) {
  HomingResult r;
  if (fsm.state != State::Homing && !fsm.request(State::Homing).ok) return r;
  for (int i = 0; i < max_ticks; ++i) {
    ++r.ticks;
    // PD toward zero with gravity compensation on z
    const double t1 = -80.0 * sim.arm.s.q1 - 8.0 * sim.arm.s.qd1;
    const double t2 = -80.0 * sim.arm.s.q2 - 8.0 * sim.arm.s.qd2;
    const double tz = -120.0 * sim.z - 20.0 * sim.zd + sim.vertical.m_z * sim.vertical.g;
    const double t4 = -40.0 * sim.q4 - 4.0 * sim.qd4;
    sim.write_torques({{t1, t2, tz, t4}});
    sim.step(0.001);
    if (std::fabs(sim.arm.s.q1) < 0.015) { sim.arm.s.q1 = 0; sim.arm.s.qd1 = 0; }
    if (std::fabs(sim.arm.s.q2) < 0.015) { sim.arm.s.q2 = 0; sim.arm.s.qd2 = 0; }
    if (std::fabs(sim.z) < 0.004) { sim.z = 0; sim.zd = 0; }
    if (std::fabs(sim.q4) < 0.015) { sim.q4 = 0; sim.qd4 = 0; }
    auto din = sim.read_digital();
    if (din.home1 && din.home2 && din.home_z && din.home4) {
      r.ok = true;
      fsm.request(State::Ready);
      return r;
    }
  }
  return r;
}

}  // namespace cell
}  // namespace prehend
