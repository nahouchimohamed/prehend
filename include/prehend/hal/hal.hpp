#pragma once

#include <array>
#include <cstdint>

namespace prehend {
namespace hal {

struct JointFeedback {
  std::array<double, 4> q{{0, 0, 0, 0}};   // t1,t2,z,t4
  std::array<double, 4> qd{{0, 0, 0, 0}};
};

struct DigitalIn {
  bool part_present = false;
  bool light_curtain_ok = true;
  bool estop_ok = true;
  bool home1 = false;
  bool home2 = false;
  bool home_z = false;
  bool home4 = false;
};

struct AnalogIn {
  double vacuum_kpa = 0.0;
  double grip_width_mm = 80.0;
  double proximity_mm = 2000.0;
};

struct DigitalOut {
  bool vacuum_valve = false;
  bool grip_close = false;
};

struct Hal {
  virtual ~Hal() = default;
  virtual void write_torques(const std::array<double, 4>& tau) = 0;
  virtual void write_digital(const DigitalOut& out) = 0;
  virtual JointFeedback read_joints() = 0;
  virtual DigitalIn read_digital() = 0;
  virtual AnalogIn read_analog() = 0;
  virtual void step(double dt) = 0;
};

}  // namespace hal
}  // namespace prehend
