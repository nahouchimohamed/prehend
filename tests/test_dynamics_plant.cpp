#include "doctest/doctest.h"
#include "prehend/dynamics/arm_plant.hpp"
#include <cmath>
using prehend::dynamics::ArmPlant;

TEST_CASE("coupled arm plant integrates equations of motion") {
  ArmPlant plant;
  plant.s.q1 = 0.2;
  plant.s.q2 = 0.5;
  for (int i = 0; i < 1000; ++i) plant.step(0.0, 0.0, 0.001);
  // friction should damp velocities
  CHECK(std::fabs(plant.s.qd1) < 1e-3);
  CHECK(std::fabs(plant.s.qd2) < 1e-3);
}
