#include "doctest/doctest.h"
#include "prehend/cell/fsm.hpp"
using prehend::cell::CellFsm;
using prehend::cell::State;

TEST_CASE("state machine with validated transitions") {
  CellFsm fsm;
  CHECK(fsm.request(State::Homing).ok);
  CHECK(fsm.request(State::Ready).ok);
  CHECK(fsm.request(State::Running).ok);
  CHECK_FALSE(fsm.request(State::Boot).ok);
  CHECK(fsm.request(State::Fault).ok);
  CHECK(fsm.reset().ok);
  CHECK(fsm.state == State::Homing);
}
