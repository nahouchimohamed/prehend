#include "doctest/doctest.h"
#include "prehend/kinematics/scara.hpp"
#include "prehend/trajectory/trapezoid.hpp"
#include <random>
using prehend::kinematics::Elbow;
using prehend::kinematics::Pose;
using prehend::kinematics::fk;
using prehend::kinematics::ik;
using prehend::trajectory::Trapezoid;

TEST_CASE("seeded randomized property tests for kinematics and trajectories") {
  std::mt19937 rng(20261208);
  std::uniform_real_distribution<double> ang(-1.5, 1.5);
  std::uniform_real_distribution<double> dist(0.01, 0.4);
  for (int i = 0; i < 200; ++i) {
    auto q = *ik(fk({ang(rng), ang(rng), 0.1, 0}), Elbow::Left);
    auto back = fk(q);
    auto q2 = ik(back, Elbow::Left);
    REQUIRE(q2);
    CHECK(std::fabs(q2->t1 - q.t1) < 1e-6);
    auto p = Trapezoid::make(dist(rng), 0.5, 2.0);
    CHECK(p.T >= 0);
    CHECK(p.s(p.T) == doctest::Approx(p.distance).epsilon(1e-6));
  }
}
