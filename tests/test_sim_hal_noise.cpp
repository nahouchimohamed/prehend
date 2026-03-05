#include "doctest/doctest.h"
#include "prehend/sim_hal/sim_hal.hpp"
#include <cmath>
using prehend::sim_hal::SimHal;

TEST_CASE("encoder quantization and sensor noise models") {
  SimHal sim;
  sim.arm.s.q1 = 0.123456;
  auto fb = sim.read_joints();
  const double scale = 2.0 * 3.14159265358979323846 / 4096.0;
  CHECK(std::fabs(fb.q[0] - sim.arm.s.q1) < scale + 0.001);
  // noise should vary across reads
  double sum = 0.0;
  for (int i = 0; i < 50; ++i) sum += sim.read_joints().q[0];
  CHECK(sum / 50.0 != doctest::Approx(sim.arm.s.q1).epsilon(1e-12));
}
