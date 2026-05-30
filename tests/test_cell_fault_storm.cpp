#include "doctest/doctest.h"
#include "prehend/cell/job.hpp"
#include <random>
using namespace prehend::cell;
using prehend::catalog::Grip;
using prehend::catalog::Item;
using prehend::sim_hal::SimHal;
using prehend::vision::Detection;

TEST_CASE("seeded fault storm scenario") {
  std::mt19937 rng(20260210);
  std::bernoulli_distribution grasp_fail(0.15);
  std::bernoulli_distribution vacuum_loss(0.05);
  std::bernoulli_distribution curtain(0.08);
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
  shelf.rows = 10;
  shelf.cols = 10;
  RecoveryPolicy pol;
  pol.by_code[2001] = "skip_item";
  pol.by_code[2002] = "retry:2";
  int injected = 0;
  for (int i = 0; i < 100; ++i) {
    if (curtain(rng)) {
      fsm.on_light_curtain(false);
      fsm.on_light_curtain(true);
      if (fsm.state == State::Paused) fsm.request(State::Running);
      ++injected;
    }
    sim.inject_bad_seal = vacuum_loss(rng);
    sim.inject_missed_part = grasp_fail(rng);
    if (sim.inject_bad_seal || sim.inject_missed_part) ++injected;
    std::vector<Detection> one = {{"pet_500", 10.0 * (i % 20), 20.0, 0, 0.9}};
    run_job(sim, fsm, cat, shelf, one, pol);
    if (fsm.state != State::Ready && fsm.state != State::Running) {
      fsm.reset();
      fsm.request(State::Ready);
    }
  }
  CHECK(injected > 0);
  const bool ok_state = fsm.state == State::Ready || fsm.state == State::Running || fsm.state == State::Homing;
  CHECK(ok_state);
}
