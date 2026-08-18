#include "doctest/doctest.h"
#include "prehend/cell/conveyor_job.hpp"
using prehend::catalog::Grip;
using prehend::catalog::Item;
using prehend::cell::run_conveyor_picks;
using prehend::sim_hal::SimHal;

TEST_CASE("conveyor pick mode in the job runner") {
  SimHal sim;
  Item item;
  item.grip = Grip::Vacuum;
  item.vacuum_threshold_kpa = -50;
  item.max_attempts = 2;
  auto r = run_conveyor_picks(sim, item, 0.1, 3);
  CHECK(r.tracked_picks >= 1);
}
