#include "doctest/doctest.h"
#include "prehend/catalog/catalog.hpp"
#include "prehend/cell/job.hpp"
using namespace prehend::cell;
using prehend::catalog::load;
using prehend::sim_hal::SimHal;
using prehend::vision::Detection;

TEST_CASE("restock job end to end in simulation") {
  const char* raw = R"([
    {"id":"pet_500","grip":"vacuum","mass_kg":0.52,"height_mm":210,"width_mm":65,"vacuum_threshold_kpa":-55,"max_attempts":2},
    {"id":"onigiri","grip":"vacuum","mass_kg":0.12,"height_mm":50,"width_mm":70,"vacuum_threshold_kpa":-45,"max_attempts":2,"fragile":true},
    {"id":"can_coffee_185","grip":"pinch","mass_kg":0.21,"height_mm":55,"width_mm":53,"pinch_width_mm":53,"max_attempts":2}
  ])";
  std::unordered_map<std::string, prehend::catalog::Item> cat;
  std::vector<std::string> errors;
  REQUIRE(load(nlohmann::json::parse(raw), cat, errors));
  SimHal sim;
  CellFsm fsm;
  fsm.request(State::Homing);
  fsm.request(State::Ready);
  Shelf shelf;
  shelf.origin_x_mm = 400;
  shelf.origin_y_mm = 200;
  shelf.origin_z_mm = 150;
  shelf.pitch_x_mm = 80;
  shelf.pitch_y_mm = 100;
  shelf.rows = 2;
  shelf.cols = 3;
  std::vector<Detection> dets = {
      {"pet_500", 100, 50, 0, 0.95},
      {"onigiri", 140, 55, 10, 0.9},
      {"can_coffee_185", 180, 48, -5, 0.92},
  };
  RecoveryPolicy pol;
  pol.by_code[2001] = "skip_item";
  auto sum = run_job(sim, fsm, cat, shelf, dets, pol);
  CHECK(sum.picks == 3);
  CHECK(sum.failures == 0);
  CHECK(sum.picks_per_min > 0.0);
}
