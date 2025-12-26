#include "doctest/doctest.h"

#include "prehend/kinematics/scara.hpp"

using prehend::kinematics::Joints;
using prehend::kinematics::jacobian;
using prehend::kinematics::manipulability;

TEST_CASE("the planar jacobian matches a finite-difference tip move") {
  const Joints q{0.3, 0.8, 0.0, 0.0};
  const auto J = jacobian(q);
  const double h = 1e-7;
  const auto p0 = prehend::kinematics::fk(q);
  Joints q1 = q;
  q1.t1 += h;
  const auto p1 = prehend::kinematics::fk(q1);
  Joints q2 = q;
  q2.t2 += h;
  const auto p2 = prehend::kinematics::fk(q2);
  CHECK(J[0][0] == doctest::Approx((p1.x - p0.x) / h).epsilon(1e-5));
  CHECK(J[1][0] == doctest::Approx((p1.y - p0.y) / h).epsilon(1e-5));
  CHECK(J[0][1] == doctest::Approx((p2.x - p0.x) / h).epsilon(1e-5));
  CHECK(J[1][1] == doctest::Approx((p2.y - p0.y) / h).epsilon(1e-5));
}

TEST_CASE("manipulability is |l1 l2 sin(t2)|") {
  const Joints q{0.0, prehend::math::kPi / 2.0, 0.0, 0.0};
  CHECK(manipulability(q) == doctest::Approx(0.325 * 0.275));
}
