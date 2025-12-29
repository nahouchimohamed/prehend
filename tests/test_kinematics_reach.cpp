#include "doctest/doctest.h"

#include "prehend/kinematics/scara.hpp"

#include <algorithm>

using prehend::kinematics::sample_reachability;

TEST_CASE("reachability sampling fills the annulus with both elbows where possible") {
  const auto samples = sample_reachability(0.02);
  REQUIRE(samples.size() > 500);
  int both = 0;
  double w_max = 0.0;
  for (const auto& s : samples) {
    if (s.left_ok && s.right_ok) {
      ++both;
    }
    w_max = std::max(w_max, std::max(s.w_left, s.w_right));
  }
  CHECK(both > 100);
  CHECK(w_max > 0.05);
}
