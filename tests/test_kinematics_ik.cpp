#include "doctest/doctest.h"

#include "prehend/kinematics/scara.hpp"

using prehend::kinematics::ArmLengths;
using prehend::kinematics::Elbow;
using prehend::kinematics::Joints;
using prehend::kinematics::Pose;
using prehend::kinematics::fk;
using prehend::kinematics::ik;

TEST_CASE("inverse kinematics recovers joints that forward kinematics produced") {
  const Joints q{0.4, -0.7, 0.05, 0.2};
  const auto p = fk(q);
  const auto left = ik(p, Elbow::Left);
  const auto right = ik(p, Elbow::Right);
  REQUIRE(left);
  REQUIRE(right);
  const auto back = fk(*left);
  CHECK(back.x == doctest::Approx(p.x).epsilon(1e-12));
  CHECK(back.y == doctest::Approx(p.y).epsilon(1e-12));
  CHECK(back.z == doctest::Approx(p.z));
  CHECK(back.yaw == doctest::Approx(p.yaw).epsilon(1e-12));
}

TEST_CASE("a pose outside the reachable annulus has no solution") {
  const Pose far{1.0, 0.0, 0.0, 0.0};
  CHECK_FALSE(ik(far, Elbow::Left));
  CHECK_FALSE(ik(far, Elbow::Right));
}

TEST_CASE("elbow selection flips the sign of the second joint") {
  const Pose p{0.4, 0.1, 0.0, 0.0};
  const auto left = ik(p, Elbow::Left);
  const auto right = ik(p, Elbow::Right);
  REQUIRE(left);
  REQUIRE(right);
  CHECK(left->t2 > 0.0);
  CHECK(right->t2 < 0.0);
}
