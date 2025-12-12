#include "doctest/doctest.h"

#include "prehend/kinematics/scara.hpp"
#include "prehend/math/math.hpp"

using prehend::kinematics::ArmLengths;
using prehend::kinematics::Joints;
using prehend::kinematics::fk;
using prehend::math::kPi;

TEST_CASE("forward kinematics reaches the expected tip for a known posture") {
  const Joints q{0.0, 0.0, 0.1, 0.0};
  const auto p = fk(q);
  CHECK(p.x == doctest::Approx(0.325 + 0.275));
  CHECK(p.y == doctest::Approx(0.0));
  CHECK(p.z == doctest::Approx(0.1));
  CHECK(p.yaw == doctest::Approx(0.0));
}

TEST_CASE("a right angle at the elbow places the tip on the y axis when the base is zero") {
  const Joints q{0.0, kPi / 2.0, 0.0, 0.0};
  const auto p = fk(q);
  CHECK(p.x == doctest::Approx(0.325));
  CHECK(p.y == doctest::Approx(0.275));
  CHECK(p.yaw == doctest::Approx(kPi / 2.0));
}
