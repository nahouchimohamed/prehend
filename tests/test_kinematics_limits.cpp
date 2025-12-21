#include "doctest/doctest.h"

#include "prehend/kinematics/scara.hpp"

using prehend::kinematics::Elbow;
using prehend::kinematics::Joints;
using prehend::kinematics::Pose;
using prehend::kinematics::ik;
using prehend::kinematics::singularity_margin;
using prehend::kinematics::within_limits;

TEST_CASE("ik rejects solutions that fall outside the joint limits") {
  // Near the base with a posture that would need an extreme second joint if forced.
  const Pose p{0.02, 0.0, 0.0, 0.0};
  CHECK_FALSE(ik(p, Elbow::Left));
  CHECK_FALSE(ik(p, Elbow::Right));
}

TEST_CASE("within_limits reports a joint vector that sits on the soft edge") {
  CHECK(within_limits(Joints{2.6, 0.0, 0.0, 0.0}));
  CHECK_FALSE(within_limits(Joints{2.61, 0.0, 0.0, 0.0}));
}

TEST_CASE("singularity margin vanishes when the arm is fully stretched") {
  CHECK(singularity_margin(Joints{0.0, 0.0, 0.0, 0.0}) == doctest::Approx(0.0));
  CHECK(singularity_margin(Joints{0.0, prehend::math::kPi / 2.0, 0.0, 0.0}) ==
        doctest::Approx(1.0));
}
