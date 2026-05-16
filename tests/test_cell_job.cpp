#include "doctest/doctest.h"
#include "prehend/cell/job.hpp"
using namespace prehend::cell;
using prehend::catalog::Grip;
using prehend::catalog::Item;
using prehend::sim_hal::SimHal;
using prehend::vision::Detection;

TEST_CASE("job runner with per-item results") {
  SimHal sim;
  CellFsm fsm;
  fsm.request(State::Homing);
  fsm.request(State::Ready);
  std::unordered_map<std::string, Item> cat;
  Item pet;
  pet.id = "pet_500";
  pet.grip = Grip::Vacuum;
  pet.vacuum_threshold_kpa = -50;
  pet.max_attempts = 2;
  cat["pet_500"] = pet;
  Shelf shelf;
  shelf.rows = 1;
  shelf.cols = 3;
  std::vector<Detection> dets = {{"pet_500", 10, 10, 0, 0.9}, {"pet_500", 30, 10, 0, 0.9}};
  RecoveryPolicy pol;
  pol.by_code[2001] = "skip_item";
  auto sum = run_job(sim, fsm, cat, shelf, dets, pol);
  CHECK(sum.picks == 2);
  CHECK(sum.items.size() == 2);
}
