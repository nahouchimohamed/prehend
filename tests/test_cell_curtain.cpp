#include "doctest/doctest.h"
#include "prehend/cell/fsm.hpp"
using prehend::cell::CellFsm;
using prehend::cell::State;

TEST_CASE("light curtain pause and latched e-stop") {
  CellFsm fsm;
  fsm.request(State::Homing);
  fsm.request(State::Ready);
  fsm.request(State::Running);
  fsm.on_light_curtain(false);
  CHECK(fsm.state == State::Paused);
  CHECK_FALSE(fsm.request(State::Running).ok);
  fsm.on_light_curtain(true);
  CHECK(fsm.request(State::Running).ok);

  fsm.request(State::EStop);
  CHECK(fsm.estop_latched);
  CHECK(fsm.state == State::EStop);
  CHECK(fsm.reset().ok);
  CHECK_FALSE(fsm.estop_latched);
}
