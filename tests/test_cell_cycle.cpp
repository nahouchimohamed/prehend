#include "doctest/doctest.h"
#include "prehend/cell/cycle.hpp"
using prehend::catalog::Grip;
using prehend::catalog::Item;
using prehend::cell::pick_and_place;
using prehend::sim_hal::SimHal;

TEST_CASE("pick and place cycle") {
  SimHal sim;
  Item item;
  item.id = "pet_500";
  item.grip = Grip::Vacuum;
  item.vacuum_threshold_kpa = -50;
  item.max_attempts = 2;
  auto r = pick_and_place(sim, item, {100, 50, 20, 0}, {200, 300, 150, 0});
  CHECK(r.ok);
  CHECK_FALSE(r.needs_assist);
}
