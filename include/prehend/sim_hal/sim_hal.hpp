#pragma once

#include "prehend/dynamics/arm_plant.hpp"
#include "prehend/dynamics/planar.hpp"
#include "prehend/hal/hal.hpp"

#include <cmath>
#include <random>

namespace prehend {
namespace sim_hal {

struct SimConfig {
  double encoder_counts = 4096.0;
  double joint_noise_std = 0.00005;
  double vacuum_ok_kpa = -60.0;
  unsigned seed = 1;
};

struct SimHal final : hal::Hal {
  dynamics::ArmPlant arm;
  dynamics::VerticalParams vertical;
  dynamics::WristParams wrist;
  double z = 0.0;
  double zd = 0.0;
  double q4 = 0.0;
  double qd4 = 0.0;
  double tau_z = 0.0;
  double tau4 = 0.0;
  hal::DigitalOut dout{};
  bool inject_bad_seal = false;
  bool inject_missed_part = false;
  double closed_grip_mm = 40.0;
  SimConfig cfg;
  std::mt19937 rng;
  std::normal_distribution<double> noise;

  explicit SimHal(SimConfig c = {})
      : cfg(c), rng(c.seed), noise(0.0, c.joint_noise_std) {}

  void write_torques(const std::array<double, 4>& tau) override {
    last_tau_ = tau;
    tau_z = tau[2];
    tau4 = tau[3];
  }

  void write_digital(const hal::DigitalOut& out) override { dout = out; }

  hal::JointFeedback read_joints() override {
    hal::JointFeedback fb;
    const double scale = 2.0 * 3.14159265358979323846 / cfg.encoder_counts;
    auto quant = [&](double q) {
      return std::round(q / scale) * scale + noise(rng);
    };
    fb.q = {{quant(arm.s.q1), quant(arm.s.q2), quant(z), quant(q4)}};
    fb.qd = {{arm.s.qd1, arm.s.qd2, zd, qd4}};
    return fb;
  }

  hal::DigitalIn read_digital() override {
    hal::DigitalIn in;
    in.light_curtain_ok = light_curtain_ok_;
    in.estop_ok = estop_ok_;
    in.part_present = part_present_ && !inject_missed_part;
    in.home1 = std::fabs(arm.s.q1) < 0.02;
    in.home2 = std::fabs(arm.s.q2) < 0.02;
    in.home_z = std::fabs(z) < 0.005;
    in.home4 = std::fabs(q4) < 0.02;
    return in;
  }

  hal::AnalogIn read_analog() override {
    hal::AnalogIn a;
    if (dout.vacuum_valve && part_present_ && !inject_bad_seal) {
      a.vacuum_kpa = cfg.vacuum_ok_kpa;
    } else if (dout.vacuum_valve) {
      a.vacuum_kpa = -10.0;
    } else {
      a.vacuum_kpa = 0.0;
    }
    a.grip_width_mm = dout.grip_close ? closed_grip_mm : 80.0;
    a.proximity_mm = proximity_mm_;
    return a;
  }

  void step(double dt) override {
    arm.step(last_tau_[0], last_tau_[1], dt);
    // vertical: tau = m*(zdd+g) + friction => zdd = (tau - m*g - fr)/m
    const double fr_z = dynamics::friction(zd, vertical.Fc, vertical.B, vertical.eps);
    const double zdd = (tau_z - vertical.m_z * vertical.g - fr_z) / vertical.m_z;
    zd += zdd * dt;
    z += zd * dt;
    const double fr4 = dynamics::friction(qd4, wrist.Fc4, wrist.B4, wrist.eps);
    const double qdd4 = (tau4 - fr4) / wrist.J4;
    qd4 += qdd4 * dt;
    q4 += qd4 * dt;
  }

  void set_part_present(bool v) { part_present_ = v; }
  void set_light_curtain_ok(bool v) { light_curtain_ok_ = v; }
  void set_estop_ok(bool v) { estop_ok_ = v; }
  void set_proximity_mm(double v) { proximity_mm_ = v; }

 private:
  std::array<double, 4> last_tau_{{0, 0, 0, 0}};
  bool part_present_ = false;
  bool light_curtain_ok_ = true;
  bool estop_ok_ = true;
  double proximity_mm_ = 2000.0;
};

}  // namespace sim_hal
}  // namespace prehend
