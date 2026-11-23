#include "doctest/doctest.h"
#include "prehend/trajectory/time_scale.hpp"
using prehend::trajectory::Trapezoid;
using prehend::trajectory::scale_to_cycle_time;

TEST_CASE("time scaling to hit a target cycle time within limits") {
  auto p = Trapezoid::make(0.5, 0.4, 1.5);
  const double T0 = p.T;
  const double achieved = scale_to_cycle_time(p, T0 * 1.5);
  CHECK(achieved == doctest::Approx(T0 * 1.5));
  CHECK(scale_to_cycle_time(p, T0 * 0.5) == doctest::Approx(achieved));  // refuse faster
}
