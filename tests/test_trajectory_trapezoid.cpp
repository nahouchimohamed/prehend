#include "doctest/doctest.h"

#include "prehend/trajectory/trapezoid.hpp"

using prehend::trajectory::Trapezoid;

TEST_CASE("a short move never reaches the velocity limit") {
  const auto p = Trapezoid::make(0.1, 1.0, 2.0);
  CHECK(p.tc == doctest::Approx(0.0));
  CHECK(p.vpeak < 1.0);
  CHECK(p.s(p.T) == doctest::Approx(0.1));
  CHECK(p.v(0.0) == doctest::Approx(0.0));
  CHECK(p.v(p.T) == doctest::Approx(0.0));
}

TEST_CASE("a long move cruises at vmax and respects acceleration") {
  const auto p = Trapezoid::make(2.0, 1.0, 2.0);
  CHECK(p.tc > 0.0);
  CHECK(p.vpeak == doctest::Approx(1.0));
  CHECK(p.s(p.T) == doctest::Approx(2.0));
  for (double t = 0.0; t <= p.T; t += 0.001) {
    CHECK(std::fabs(p.v(t)) <= 1.0 + 1e-9);
    CHECK(std::fabs(p.a(t)) <= 2.0 + 1e-9);
  }
}

TEST_CASE("the covered distance equals the integral of velocity") {
  const auto p = Trapezoid::make(1.25, 0.8, 1.5);
  double acc = 0.0;
  const double dt = 0.0005;
  for (double t = 0.0; t < p.T; t += dt) {
    acc += p.v(t) * dt;
  }
  CHECK(acc == doctest::Approx(p.distance).epsilon(1e-3));
}
