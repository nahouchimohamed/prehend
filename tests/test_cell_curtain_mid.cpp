#include "doctest/doctest.h"
#include "prehend/cell/fsm.hpp"
using prehend::cell::CellFsm;
using prehend::cell::State;

TEST_CASE("light curtain break pauses and resumes mid move") {
  CellFsm fsm;
  fsm.request(State::Homing);
  fsm.request(State::Ready);
  fsm.request(State::Running);
  fsm.on_light_curtain(false);
  CHECK(fsm.state == State::Paused);
  const double ov = fsm.speed_override;
  fsm.on_light_curtain(true);
  CHECK(fsm.request(State::Running).ok);
  CHECK(fsm.speed_override == doctest::Approx(ov));
}
