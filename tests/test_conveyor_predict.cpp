#include "doctest/doctest.h"
#include "prehend/conveyor/conveyor.hpp"
using prehend::conveyor::MovingItem;

TEST_CASE("pick pose prediction for moving items") {
  MovingItem it;
  it.x_c = 0.1;
  it.t_d = 0.0;
  CHECK(it.pose_x(1.0, 0.25) == doctest::Approx(0.35));
}
