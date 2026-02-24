#include "doctest/doctest.h"
#include "prehend/dynamics/planar.hpp"
#include <cmath>
using namespace prehend::dynamics;

TEST_CASE("payload and friction contribute to inverse dynamics") {
  LinkParams p;
  FrictionParams f;
  double tau1a, tau2a, tau1b, tau2b;
  inverse_dynamics(p, f, 0.0, 0.6, 0.2, -0.1, 0.5, -0.3, tau1a, tau2a);
  inverse_dynamics(p, f, 0.4, 0.6, 0.2, -0.1, 0.5, -0.3, tau1b, tau2b);
  CHECK(std::fabs(tau1b) > std::fabs(tau1a));
  VerticalParams v;
  CHECK(vertical_torque(v, 0.0, 0.0) == doctest::Approx(v.m_z * v.g));
  WristParams w;
  CHECK(wrist_torque(w, 1.0, 0.0, 0.01) > wrist_torque(w, 1.0, 0.0, 0.0));
}
