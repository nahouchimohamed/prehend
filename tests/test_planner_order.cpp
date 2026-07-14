#include "doctest/doctest.h"
#include "prehend/planner/planner.hpp"
#include <numeric>
using prehend::kinematics::Joints;
using prehend::planner::joint_travel_cost;
using prehend::planner::order_picks;

TEST_CASE("pick ordering by joint-space travel time with 2-opt") {
  std::array<double, 4> vmax{{2, 2, 0.5, 3}};
  std::vector<Joints> poses;
  // seeded 40-item tray in a poor snake order
  for (int r = 0; r < 5; ++r)
    for (int c = 0; c < 8; ++c)
      poses.push_back({0.1 * c, 0.15 * ((r % 2) ? (7 - c) : c), 0.1, 0});
  auto order = order_picks(poses, vmax);
  CHECK(order.size() == 40);
  auto cost = [&](const std::vector<int>& o) {
    double s = 0;
    for (std::size_t i = 1; i < o.size(); ++i) s += joint_travel_cost(poses[o[i - 1]], poses[o[i]], vmax);
    return s;
  };
  std::vector<int> identity(40);
  std::iota(identity.begin(), identity.end(), 0);
  CHECK(cost(order) <= cost(identity) + 1e-9);
  CHECK(cost(order) < cost(identity));
}

// ordering reduces cycle time on a seeded 40-item tray

