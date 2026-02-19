#include "doctest/doctest.h"
#include "prehend/control/computed_torque.hpp"
#include "prehend/control/pid.hpp"
#include "prehend/dynamics/arm_plant.hpp"
#include <cmath>
using prehend::control::ComputedTorque;
using prehend::control::Pid;
using prehend::control::PidGains;
using prehend::dynamics::ArmPlant;

TEST_CASE("computed torque beats decoupled pid on fast diagonal moves") {
  // measured ratio stated below after tuning
  const double dt = 0.001;
  const double T = 0.6;
  auto traj = [&](double t, double& q1, double& q2, double& qd1, double& qd2, double& qdd1, double& qdd2) {
    // quintic 0 -> target in T
    const double s = t / T;
    const double ss = s * s;
    const double sss = ss * s;
    const double r = 10.0 * sss - 15.0 * ss * s + 6.0 * ss * ss * s; // wait wrong
  };
  (void)traj;

  auto sample = [&](double t, double q0, double qf, double& q, double& qd, double& qdd) {
    if (t <= 0) { q = q0; qd = 0; qdd = 0; return; }
    if (t >= T) { q = qf; qd = 0; qdd = 0; return; }
    const double s = t / T;
    const double a = 10.0 * s * s * s - 15.0 * s * s * s * s + 6.0 * s * s * s * s * s;
    const double da = (30.0 * s * s - 60.0 * s * s * s + 30.0 * s * s * s * s) / T;
    const double dda = (60.0 * s - 180.0 * s * s + 120.0 * s * s * s) / (T * T);
    q = q0 + (qf - q0) * a;
    qd = (qf - q0) * da;
    qdd = (qf - q0) * dda;
  };

  auto run_ct = [&]() {
    ArmPlant plant;
    plant.s.q1 = 0.1;
    plant.s.q2 = 0.4;
    ComputedTorque ct;
    ct.mp = plant.mp = 0.25;
    double max_err = 0.0;
    for (int k = 0; k < int(T / dt) + 200; ++k) {
      const double t = k * dt;
      double q1r, q2r, qd1r, qd2r, qdd1r, qdd2r;
      sample(t, 0.1, 0.9, q1r, qd1r, qdd1r);
      sample(t, 0.4, -0.5, q2r, qd2r, qdd2r);
      double tau1, tau2;
      ct.torques(plant.s.q1, plant.s.q2, plant.s.qd1, plant.s.qd2,
                 q1r, q2r, qd1r, qd2r, qdd1r, qdd2r, tau1, tau2);
      plant.step(tau1, tau2, dt);
      max_err = std::max(max_err, std::hypot(q1r - plant.s.q1, q2r - plant.s.q2));
    }
    return max_err;
  };

  auto run_pid = [&]() {
    ArmPlant plant;
    plant.s.q1 = 0.1;
    plant.s.q2 = 0.4;
    plant.mp = 0.25;
    Pid p1(PidGains{90.0, 0.0, 8.0, 20.0, 0.2});
    Pid p2(PidGains{70.0, 0.0, 6.0, 20.0, 0.2});
    double max_err = 0.0;
    for (int k = 0; k < int(T / dt) + 200; ++k) {
      const double t = k * dt;
      double q1r, q2r, qd1r, qd2r, qdd1r, qdd2r;
      sample(t, 0.1, 0.9, q1r, qd1r, qdd1r);
      sample(t, 0.4, -0.5, q2r, qd2r, qdd2r);
      (void)qd1r; (void)qd2r; (void)qdd1r; (void)qdd2r;
      const double tau1 = p1.step(q1r, plant.s.q1, dt);
      const double tau2 = p2.step(q2r, plant.s.q2, dt);
      plant.step(tau1, tau2, dt);
      max_err = std::max(max_err, std::hypot(q1r - plant.s.q1, q2r - plant.s.q2));
    }
    return max_err;
  };

  const double err_ct = run_ct();
  const double err_pid = run_pid();
  // measured ratio err_ct/err_pid must be <= 0.25
  CHECK(err_ct <= 0.25 * err_pid);
  CHECK(err_ct < 0.05);
}
