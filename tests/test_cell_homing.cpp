#include "doctest/doctest.h"
#include "prehend/cell/homing.hpp"
using prehend::cell::CellFsm;
using prehend::cell::State;
using prehend::cell::home_axes;
using prehend::sim_hal::SimHal;

TEST_CASE("homing sequence") {
  SimHal sim;
  sim.arm.s.q1 = 0.3;
  sim.arm.s.q2 = -0.2;
  sim.z = 0.05;
  sim.q4 = 0.1;
  CellFsm fsm;
  fsm.request(State::Homing);
  auto r = home_axes(sim, fsm);
  CHECK(r.ok);
  CHECK(fsm.state == State::Ready);
}
