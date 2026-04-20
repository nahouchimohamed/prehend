#include "doctest/doctest.h"
#include "prehend/tool/grasp.hpp"
using prehend::catalog::Grip;
using prehend::catalog::Item;
using prehend::sim_hal::SimHal;
using prehend::tool::GraspSequencer;

TEST_CASE("grasp sequencer for vacuum and pinch grips") {
  SimHal sim;
  sim.set_part_present(true);
  Item vacuum;
  vacuum.id = "pet_500";
  vacuum.grip = Grip::Vacuum;
  vacuum.vacuum_threshold_kpa = -50;
  vacuum.max_attempts = 1;
  GraspSequencer gs;
  gs.item = vacuum;
  auto r = gs.run(sim, 10, 20);
  CHECK(r.ok);

  Item pinch;
  pinch.id = "can";
  pinch.grip = Grip::Pinch;
  pinch.pinch_width_mm = 40;
  pinch.max_attempts = 1;
  gs.item = pinch;
  r = gs.run(sim, 0, 0);
  CHECK(r.ok);
}
