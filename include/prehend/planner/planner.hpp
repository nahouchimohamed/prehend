#pragma once

#include "prehend/kinematics/scara.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace prehend {
namespace planner {

struct Waypoints {
  kinematics::Pose approach;
  kinematics::Pose target;
  kinematics::Pose retreat;
};

inline Waypoints approach_retreat(const kinematics::Pose& target, double z_clear) {
  Waypoints w;
  w.target = target;
  w.approach = target;
  w.approach.z = z_clear;
  w.retreat = w.approach;
  return w;
}

inline Waypoints shelf_place(const kinematics::Pose& slot, double z_clear, double approach_y_offset) {
  Waypoints w = approach_retreat(slot, z_clear);
  w.approach.y = slot.y - approach_y_offset;  // approach along +y from shelf front
  w.approach.z = z_clear;
  return w;
}

inline double joint_travel_cost(const kinematics::Joints& a, const kinematics::Joints& b,
                                const std::array<double, 4>& vmax) {
  const double d1 = std::fabs(b.t1 - a.t1) / vmax[0];
  const double d2 = std::fabs(b.t2 - a.t2) / vmax[1];
  const double d3 = std::fabs(b.z - a.z) / vmax[2];
  const double d4 = std::fabs(b.t4 - a.t4) / vmax[3];
  return std::max(std::max(d1, d2), std::max(d3, d4));
}

inline std::vector<int> order_picks(const std::vector<kinematics::Joints>& poses,
                                    const std::array<double, 4>& vmax) {
  const int n = static_cast<int>(poses.size());
  std::vector<int> order(n);
  for (int i = 0; i < n; ++i) order[i] = i;
  // nearest neighbour from 0
  std::vector<int> nn;
  std::vector<char> used(n, 0);
  int cur = 0;
  nn.push_back(cur);
  used[cur] = 1;
  for (int k = 1; k < n; ++k) {
    int best = -1;
    double best_c = 1e100;
    for (int j = 0; j < n; ++j) {
      if (used[j]) continue;
      const double c = joint_travel_cost(poses[cur], poses[j], vmax);
      if (c < best_c) { best_c = c; best = j; }
    }
    used[best] = 1;
    nn.push_back(best);
    cur = best;
  }
  // 2-opt
  auto path_cost = [&](const std::vector<int>& o) {
    double s = 0;
    for (int i = 1; i < n; ++i) s += joint_travel_cost(poses[o[i - 1]], poses[o[i]], vmax);
    return s;
  };
  bool improved = true;
  while (improved) {
    improved = false;
    for (int i = 1; i < n - 1; ++i) {
      for (int k = i + 1; k < n; ++k) {
        std::vector<int> cand = nn;
        std::reverse(cand.begin() + i, cand.begin() + k + 1);
        if (path_cost(cand) + 1e-12 < path_cost(nn)) {
          nn = cand;
          improved = true;
        }
      }
    }
  }
  return nn;
}

}  // namespace planner
}  // namespace prehend
