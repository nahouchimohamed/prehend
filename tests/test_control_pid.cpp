#include "doctest/doctest.h"

#include "prehend/control/pid.hpp"
#include "prehend/control/plant.hpp"

#include <cmath>

using prehend::control::JointPlant;
using prehend::control::Pid;
using prehend::control::PidGains;

TEST_CASE("pid step response settles with little overshoot") {
  JointPlant plant;
  Pid pid(PidGains{80.0, 5.0, 3.0, 50.0, 0.15});
  const double target = 0.5;
  const double dt = 0.001;
  double peak = 0.0;
  double settle_t = 1e9;
  for (int k = 0; k < 2000; ++k) {
    const double t = k * dt;
    plant.step(pid.step(target, plant.q, dt), dt);
    peak = std::max(peak, plant.q);
    if (std::fabs(plant.q - target) < 0.01 && t > 0.02 && settle_t > 1e8) {
      settle_t = t;
    }
  }
  CHECK((peak - target) / target < 0.05);
  CHECK(settle_t < 0.15);  // plan: <5% overshoot, <0.15 s, <2 mrad hold
  double max_err = 0.0;
  for (int k = 0; k < 500; ++k) {
    plant.step(pid.step(target, plant.q, dt), dt);
    max_err = std::max(max_err, std::fabs(target - plant.q));
  }
  CHECK(max_err < 0.002);
}
