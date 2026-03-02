#include "doctest/doctest.h"
#include "prehend/sim_hal/sim_hal.hpp"
using prehend::sim_hal::SimHal;

TEST_CASE("simulated cell with coupled arm, vertical axis, wrist and digital io") {
  SimHal sim;
  sim.set_part_present(true);
  sim.write_digital({true, false});
  for (int i = 0; i < 10; ++i) sim.step(0.001);
  auto din = sim.read_digital();
  CHECK(din.part_present);
  auto ain = sim.read_analog();
  CHECK(ain.vacuum_kpa < -50.0);
  sim.inject_bad_seal = true;
  ain = sim.read_analog();
  CHECK(ain.vacuum_kpa > -20.0);
}
