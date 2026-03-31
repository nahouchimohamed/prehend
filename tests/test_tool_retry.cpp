#include "doctest/doctest.h"
#include "prehend/tool/grasp.hpp"
using prehend::catalog::Grip;
using prehend::catalog::Item;
using prehend::sim_hal::SimHal;
using prehend::tool::GraspSequencer;

TEST_CASE("retry with offset after a failed grasp") {
  SimHal sim;
  sim.set_part_present(true);
  sim.inject_bad_seal = true;
  Item item;
  item.grip = Grip::Vacuum;
  item.vacuum_threshold_kpa = -50;
  item.max_attempts = 3;
  GraspSequencer gs;
  gs.item = item;
  gs.yaw_rad = 0.0;
  auto r = gs.run(sim, 100, 50);
  CHECK_FALSE(r.ok);
  CHECK(r.attempts == 3);
  CHECK(r.pick_x_mm == doctest::Approx(104.0));  // 2 mm * 2 offsets
}
