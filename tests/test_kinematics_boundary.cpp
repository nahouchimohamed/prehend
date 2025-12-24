#include "doctest/doctest.h"

#include "prehend/kinematics/scara.hpp"

using prehend::kinematics::ArmLengths;
using prehend::kinematics::Elbow;
using prehend::kinematics::Pose;
using prehend::kinematics::fk;
using prehend::kinematics::ik;

TEST_CASE("full extension sits on the acos domain boundary and still round-trips") {
  const ArmLengths L{};
  const double reach = L.l1 + L.l2;
  const Pose tip{reach, 0.0, 0.0, 0.0};
  const auto q = ik(tip, Elbow::Left);
  REQUIRE(q);
  CHECK(q->t2 == doctest::Approx(0.0).epsilon(1e-9));
  const auto back = fk(*q);
  CHECK(back.x == doctest::Approx(reach).epsilon(1e-9));
  CHECK(back.y == doctest::Approx(0.0).epsilon(1e-9));
}

TEST_CASE("a millimetre past full extension is unreachable") {
  const ArmLengths L{};
  const Pose tip{L.l1 + L.l2 + 0.001, 0.0, 0.0, 0.0};
  CHECK_FALSE(ik(tip, Elbow::Left));
  CHECK_FALSE(ik(tip, Elbow::Right));
}
