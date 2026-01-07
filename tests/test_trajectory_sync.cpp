#include "doctest/doctest.h"

#include "prehend/trajectory/sync.hpp"

#include <cmath>

using prehend::trajectory::sync_move;

TEST_CASE("synchronized joints finish together and keep their limits") {
  const std::array<double, 4> q0{0, 0, 0, 0};
  const std::array<double, 4> q1{0.5, -0.2, 0.1, 0.3};
  const std::array<double, 4> vmax{1, 1, 0.5, 2};
  const std::array<double, 4> amax{2, 2, 1, 4};
  const auto path = sync_move(q0, q1, vmax, amax, 0.001);
  REQUIRE(path.size() > 2);
  const auto& last = path.back();
  for (int i = 0; i < 4; ++i) {
    CHECK(last.q[i] == doctest::Approx(q1[i]).epsilon(1e-6));
  }
  for (const auto& s : path) {
    for (int i = 0; i < 4; ++i) {
      CHECK(std::fabs(s.qd[i]) <= vmax[i] + 1e-6);
      CHECK(std::fabs(s.qdd[i]) <= amax[i] + 1e-6);
    }
  }
}

TEST_CASE("a zero move is a single sample") {
  const std::array<double, 4> q{0.1, 0.2, 0.3, 0.4};
  const auto path = sync_move(q, q, {1, 1, 1, 1}, {1, 1, 1, 1});
  REQUIRE(path.size() == 1);
  CHECK(path[0].q[0] == doctest::Approx(0.1));
}
