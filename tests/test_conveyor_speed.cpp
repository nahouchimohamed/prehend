#include "doctest/doctest.h"
#include "prehend/cell/conveyor_job.hpp"
using prehend::catalog::Grip;
using prehend::catalog::Item;
using prehend::cell::run_conveyor_picks;
using prehend::sim_hal::SimHal;

TEST_CASE("tracked picks succeed at belt speeds up to 0.25 m/s") {
  SimHal sim;
  Item item;
  item.grip = Grip::Vacuum;
  item.vacuum_threshold_kpa = -50;
  item.max_attempts = 2;
  auto r = run_conveyor_picks(sim, item, 0.25, 5);
  CHECK(r.tracked_picks >= 3);
  CHECK(r.misses <= 2);
}
