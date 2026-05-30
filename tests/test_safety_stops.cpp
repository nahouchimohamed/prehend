#include "doctest/doctest.h"
#include "prehend/safety/safety.hpp"
using prehend::safety::StopCategory;
using prehend::safety::StopController;

TEST_CASE("stop categories with controlled ramp-down") {
  StopController s0;
  s0.begin(StopCategory::Stop0, 1.0, 2.0);
  CHECK(s0.torque_off);
  CHECK(s0.done);

  StopController s1;
  s1.begin(StopCategory::Stop1, 1.0, 2.0);
  while (!s1.done) s1.step(0.001);
  CHECK(s1.torque_off);
  CHECK(s1.qd == doctest::Approx(0.0));

  StopController s2;
  s2.begin(StopCategory::Stop2, 0.5, 1.0);
  while (!s2.done) s2.step(0.001);
  CHECK_FALSE(s2.torque_off);
  CHECK(s2.qd == doctest::Approx(0.0));
}
