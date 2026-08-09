#include "doctest/doctest.h"
#include "prehend/conveyor/follow.hpp"
using prehend::conveyor::FollowTarget;
using prehend::conveyor::MovingItem;

TEST_CASE("follow-target control during grasp") {
  FollowTarget ft;
  ft.vb = 0.15;
  ft.item.x_c = 0.35;
  ft.item.y = 0.15;
  ft.item.z = 0.05;
  auto q0 = ft.sample(0.0);
  auto q1 = ft.sample(0.2);
  REQUIRE(q0);
  REQUIRE(q1);
  CHECK(q1->t1 != doctest::Approx(q0->t1).epsilon(1e-12));
}
