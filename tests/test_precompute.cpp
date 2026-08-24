#include "doctest/doctest.h"
#include "prehend/trajectory/precompute.hpp"
using prehend::kinematics::Elbow;
using prehend::kinematics::Pose;
using prehend::trajectory::precompute_cartesian;

TEST_CASE("precompute cartesian samples once per move") {
  Pose a{0.4, 0.1, 0.1, 0};
  Pose b{0.35, 0.15, 0.1, 0};
  auto r = precompute_cartesian(a, b, Elbow::Left, 0.3, 1.0, 0.01);
  CHECK(r.fault.empty());
  CHECK(r.samples.size() > 5);
}
