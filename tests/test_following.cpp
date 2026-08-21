#include "doctest/doctest.h"
#include "prehend/telemetry/following.hpp"
using prehend::telemetry::FollowingErrorStats;

TEST_CASE("per-axis following error statistics") {
  FollowingErrorStats s;
  s.sample({{0.01, -0.02, 0.0, 0.005}});
  s.sample({{0.02, 0.01, 0.001, -0.004}});
  s.finalize();
  CHECK(s.max_abs[0] == doctest::Approx(0.02));
  CHECK(s.rms[1] > 0.0);
}
