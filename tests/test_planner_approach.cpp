#include "doctest/doctest.h"
#include "prehend/planner/planner.hpp"
using prehend::kinematics::Pose;
using prehend::planner::approach_retreat;
using prehend::planner::shelf_place;

TEST_CASE("approach and retreat clearance planning") {
  Pose t{0.4, 0.2, 0.05, 0};
  auto w = approach_retreat(t, 0.15);
  CHECK(w.approach.z == doctest::Approx(0.15));
  CHECK(w.target.z == doctest::Approx(0.05));
  auto s = shelf_place(t, 0.15, 0.1);
  CHECK(s.approach.y == doctest::Approx(0.1));
}
