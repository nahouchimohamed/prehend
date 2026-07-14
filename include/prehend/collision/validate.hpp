#pragma once

#include "prehend/collision/collision.hpp"
#include "prehend/kinematics/scara.hpp"

#include <vector>

namespace prehend {
namespace collision {

inline Capsule2 link_capsule(const kinematics::Joints& q, int link, const kinematics::ArmLengths& L = {},
                             double radius = 0.03) {
  const double c1 = std::cos(q.t1), s1 = std::sin(q.t1);
  math::Vec2 p0{0, 0};
  math::Vec2 p1{L.l1 * c1, L.l1 * s1};
  math::Vec2 p2{p1.x + L.l2 * std::cos(q.t1 + q.t2), p1.y + L.l2 * std::sin(q.t1 + q.t2)};
  Capsule2 c;
  c.r = radius;
  c.z_min = q.z - 0.02;
  c.z_max = q.z + 0.02;
  if (link == 1) { c.a = p0; c.b = p1; }
  else { c.a = p1; c.b = p2; }
  return c;
}

inline bool validate_trajectory(const std::vector<kinematics::Joints>& samples,
                                const std::vector<Aabb>& obstacles, double margin_m = 0.005) {
  for (const auto& q : samples) {
    for (int link = 1; link <= 2; ++link) {
      Capsule2 cap = link_capsule(q, link);
      for (const auto& box : obstacles) {
        if (capsule_aabb_clearance(cap, box) < margin_m) return false;
      }
    }
  }
  return true;
}

}  // namespace collision
}  // namespace prehend
