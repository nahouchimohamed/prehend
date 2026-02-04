#include "doctest/doctest.h"
#include "prehend/control/plant.hpp"
using prehend::control::JointPlant;
TEST_CASE("a constant torque on the plant reaches a steady velocity") {
  JointPlant plant{0.05, 0.1, 0.0, 0.0};
  for (int k = 0; k < 5000; ++k) plant.step(0.2, 0.001);
  CHECK(plant.qd == doctest::Approx(0.2 / plant.B).epsilon(1e-3));
}
