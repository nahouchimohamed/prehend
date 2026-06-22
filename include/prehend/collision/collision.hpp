#pragma once

#include "prehend/math/math.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace prehend {
namespace collision {

struct Capsule2 {
  math::Vec2 a;
  math::Vec2 b;
  double r = 0.0;
  double z_min = 0.0;
  double z_max = 1.0;
};

struct Aabb {
  double xmin = 0, xmax = 0, ymin = 0, ymax = 0, zmin = 0, zmax = 0;
};

inline double point_segment_dist(math::Vec2 p, math::Vec2 a, math::Vec2 b) {
  const math::Vec2 ab = b - a;
  const double den = math::dot(ab, ab);
  double t = den > 0 ? math::dot(p - a, ab) / den : 0.0;
  t = math::clamp(t, 0.0, 1.0);
  const math::Vec2 q{a.x + ab.x * t, a.y + ab.y * t};
  return math::norm(p - q);
}

inline double segment_box_distance(math::Vec2 a, math::Vec2 b, const Aabb& box) {
  // ternary search over segment parameter (convex)
  auto dist_at = [&](double t) {
    math::Vec2 p{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
    const double cx = math::clamp(p.x, box.xmin, box.xmax);
    const double cy = math::clamp(p.y, box.ymin, box.ymax);
    return std::hypot(p.x - cx, p.y - cy);
  };
  double lo = 0.0, hi = 1.0;
  for (int i = 0; i < 40; ++i) {
    const double m1 = lo + (hi - lo) / 3.0;
    const double m2 = hi - (hi - lo) / 3.0;
    if (dist_at(m1) < dist_at(m2)) hi = m2;
    else lo = m1;
  }
  return dist_at(0.5 * (lo + hi));
}

inline double capsule_aabb_clearance(const Capsule2& cap, const Aabb& box) {
  if (cap.z_max < box.zmin || cap.z_min > box.zmax) return 1e9;
  return segment_box_distance(cap.a, cap.b, box) - cap.r;
}

}  // namespace collision
}  // namespace prehend
