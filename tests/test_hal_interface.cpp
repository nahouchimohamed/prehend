#include "doctest/doctest.h"
#include "prehend/hal/hal.hpp"
using prehend::hal::DigitalOut;
using prehend::hal::Hal;

struct NullHal final : Hal {
  std::array<double, 4> last_tau{{0, 0, 0, 0}};
  DigitalOut last_out{};
  void write_torques(const std::array<double, 4>& tau) override { last_tau = tau; }
  void write_digital(const DigitalOut& out) override { last_out = out; }
  prehend::hal::JointFeedback read_joints() override { return {}; }
  prehend::hal::DigitalIn read_digital() override { return {}; }
  prehend::hal::AnalogIn read_analog() override { return {}; }
  void step(double) override {}
};

TEST_CASE("hardware abstraction interface is callable") {
  NullHal h;
  h.write_torques({{1, 2, 3, 4}});
  DigitalOut o;
  o.vacuum_valve = true;
  h.write_digital(o);
  CHECK(h.last_tau[0] == doctest::Approx(1.0));
  CHECK(h.last_out.vacuum_valve);
}
