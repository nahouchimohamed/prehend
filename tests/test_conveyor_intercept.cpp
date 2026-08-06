#include "doctest/doctest.h"
#include "prehend/conveyor/conveyor.hpp"
#include <cmath>
using prehend::conveyor::MovingItem;
using prehend::conveyor::intercept_time;

TEST_CASE("intercept planning with reachability window") {
  MovingItem it;
  it.x_c = 0.2;
  it.y = 0.1;
  it.t_d = 0.0;
  auto mt = [](double x, double, double) { return 0.4 + 0.1 * std::fabs(x); };
  const double tp = intercept_time(it, 0.0, 0.1, 0.0, 0.8, mt);
  CHECK(tp > 0.0);
  CHECK(it.pose_x(tp, 0.1) >= 0.0);
  CHECK(it.pose_x(tp, 0.1) <= 0.8);
  const double miss = intercept_time(it, 0.0, 2.0, 0.0, 0.3, mt);
  CHECK(miss < 0.0);
}
