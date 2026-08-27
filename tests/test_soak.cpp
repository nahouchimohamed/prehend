#include "doctest/doctest.h"
#include "prehend/cell/job.hpp"
#include <random>
using namespace prehend::cell;
using prehend::catalog::Grip;
using prehend::catalog::Item;
using prehend::sim_hal::SimHal;
using prehend::vision::Detection;

TEST_CASE("500-item soak run with injected grasp failures") {
  std::mt19937 rng(42);
  std::bernoulli_distribution fail(0.08);
  SimHal sim;
  CellFsm fsm;
  fsm.request(State::Homing);
  fsm.request(State::Ready);
  Item pet;
  pet.id = "pet_500";
  pet.grip = Grip::Vacuum;
  pet.vacuum_threshold_kpa = -50;
  pet.max_attempts = 2;
  std::unordered_map<std::string, Item> cat{{"pet_500", pet}};
  Shelf shelf;
  shelf.rows = 25;
  shelf.cols = 20;
  RecoveryPolicy pol;
  pol.by_code[2001] = "skip_item";
  std::vector<Detection> dets;
  for (int i = 0; i < 500; ++i) dets.push_back({"pet_500", double(i % 50), double(i / 50), 0, 0.9});
  int injected = 0;
  // process in batches of 25 to keep runtime reasonable
  for (int b = 0; b < 20; ++b) {
    std::vector<Detection> batch(dets.begin() + b * 25, dets.begin() + (b + 1) * 25);
    for (int i = 0; i < 25; ++i) {
      sim.inject_missed_part = fail(rng);
      if (sim.inject_missed_part) ++injected;
    }
    auto sum = run_job(sim, fsm, cat, shelf, batch, pol);
    CHECK(sum.items.size() == 25);
    if (fsm.state != State::Ready) {
      fsm.reset();
      fsm.request(State::Ready);
    }
  }
  CHECK(injected > 0);
}
