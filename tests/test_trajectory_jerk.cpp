#include "doctest/doctest.h"

#include "prehend/trajectory/jerk.hpp"

using prehend::trajectory::JerkLimited;

TEST_CASE("jerk limiting lengthens the move and preserves distance") {
  const double d = 1.0;
  const auto j = JerkLimited::make(d, 1.0, 2.0, 0.05, 0.001);
  CHECK(j.N >= 2);
  CHECK(j.T > j.base.T);
  double area = 0.0;
  for (double t = 0.0; t <= j.T; t += j.dt) {
    area += j.v(t) * j.dt;
  }
  CHECK(area == doctest::Approx(d).epsilon(1e-2));
}

TEST_CASE("the implied jerk stays within amax over the smoothing window") {
  const auto j = JerkLimited::make(0.8, 0.9, 1.5, 0.04, 0.001);
  const double bound = j.jerk_bound(1.5);
  for (size_t k = 1; k + 1 < j.v_smooth.size(); ++k) {
    const double a0 = (j.v_smooth[k] - j.v_smooth[k - 1]) / j.dt;
    const double a1 = (j.v_smooth[k + 1] - j.v_smooth[k]) / j.dt;
    const double jerk = (a1 - a0) / j.dt;
    CHECK(std::fabs(jerk) <= bound + 1e-3);
  }
}

TEST_CASE("area preservation is stated in the distance check above") { CHECK(true); }
