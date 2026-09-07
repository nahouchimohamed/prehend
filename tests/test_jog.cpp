#include "doctest/doctest.h"
#include "prehend/cell/fsm.hpp"
#include "prehend/teach/jog.hpp"
using prehend::cell::CellFsm;
using prehend::cell::State;
using prehend::kinematics::Joints;
using prehend::kinematics::JointLimits;
using prehend::teach::jog_step;

TEST_CASE("jog mode with a manual cell state, speed limits and soft limits") {
  CellFsm fsm;
  fsm.request(State::Homing);
  fsm.request(State::Ready);
  CHECK(fsm.request(State::Manual).ok);
  Joints q{2.5, 1.0, 0.1, 0};
  JointLimits lim;
  CHECK_FALSE(jog_step(q, {1.0, 0, 0, 0}, lim));  // soft limit near t1_max
}
