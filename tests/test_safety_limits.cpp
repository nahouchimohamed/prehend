#include "doctest/doctest.h"
#include "prehend/safety/safety.hpp"
using prehend::safety::StopCategory;
using prehend::safety::StopController;
using prehend::safety::joint_limit_scale;

TEST_CASE("joint limit proximity slow-down and cartesian speed monitor") {
  CHECK(joint_limit_scale(0.0, -1.0, 1.0, 0.1) == doctest::Approx(1.0));
  CHECK(joint_limit_scale(0.95, -1.0, 1.0, 0.1) == doctest::Approx(0.5));
  CHECK(joint_limit_scale(0.995, -1.0, 1.0, 0.1) == doctest::Approx(0.1));
  std::array<double, 2> r0{{-0.3, -0.1}};
  std::array<double, 2> r1{{0.2, 0.15}};
  const double v = prehend::safety::tcp_speed(r0, r1, 1.0, 0.5, 0.1);
  CHECK(v > 0.0);
}
