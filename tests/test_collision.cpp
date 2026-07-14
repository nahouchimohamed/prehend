#include "doctest/doctest.h"
#include "prehend/collision/collision.hpp"
using prehend::collision::Aabb;
using prehend::collision::Capsule2;
using prehend::collision::capsule_aabb_clearance;
using prehend::math::Vec2;

TEST_CASE("link capsules and box obstacles with distance queries") {
  Capsule2 cap{{0, 0}, {0.3, 0}, 0.02, 0, 0.2};
  Aabb box{0.4, 0.5, -0.05, 0.05, 0, 0.2};
  CHECK(capsule_aabb_clearance(cap, box) > 0.05);
  Aabb near{0.25, 0.35, -0.05, 0.05, 0, 0.2};
  CHECK(capsule_aabb_clearance(cap, near) < 0.05);
}
