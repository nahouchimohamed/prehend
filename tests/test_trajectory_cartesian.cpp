#include "doctest/doctest.h"

#include "prehend/trajectory/cartesian.hpp"

using prehend::kinematics::Elbow;
using prehend::kinematics::Pose;
using prehend::trajectory::cartesian_line;

TEST_CASE("a short cartesian line samples through ik without faults") {
  const Pose a{0.45, 0.0, 0.05, 0.0};
  const Pose b{0.40, 0.10, 0.05, 0.2};
  const auto path = cartesian_line(a, b, Elbow::Left, 0.3, 1.0);
  CHECK(path.fault.empty());
  REQUIRE(path.samples.size() > 10);
  CHECK(path.samples.front().pose.x == doctest::Approx(a.x));
  CHECK(path.samples.back().pose.x == doctest::Approx(b.x).epsilon(1e-6));
  CHECK(path.samples.back().pose.y == doctest::Approx(b.y).epsilon(1e-6));
}

TEST_CASE("an unreachable cartesian end aborts before finishing") {
  const Pose a{0.45, 0.0, 0.0, 0.0};
  const Pose b{1.0, 0.0, 0.0, 0.0};
  const auto path = cartesian_line(a, b, Elbow::Left, 0.3, 1.0);
  CHECK_FALSE(path.fault.empty());
  CHECK((path.fault == "ik_unreachable" || path.fault == "joint_jump"));
}
