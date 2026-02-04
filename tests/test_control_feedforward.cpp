#include "doctest/doctest.h"
#include "prehend/control/feedforward.hpp"
#include "prehend/control/plant.hpp"
#include <cmath>
using prehend::control::FeedforwardGains;
using prehend::control::JointPlant;
using prehend::control::Pid;
using prehend::control::PidGains;
using prehend::control::with_feedforward;

TEST_CASE("velocity and acceleration feedforward cuts ramp error") {
  const double dt = 0.001;
  const double qd_ref = 0.5;
  auto run = [&](bool use_ff) {
    JointPlant plant;
    Pid pid(PidGains{40.0, 2.0, 3.0, 20.0, 0.2});
    FeedforwardGains ff{plant.J, plant.B};
    double max_err = 0.0;
    for (int k = 0; k < 1500; ++k) {
      const double t = k * dt;
      double qdr = qd_ref;
      double qddr = 0.0;
      double q_ref = 0.0;
      if (t < 0.25) {
        qddr = qd_ref / 0.25;
        qdr = qddr * t;
        q_ref = 0.5 * qddr * t * t;
      } else {
        q_ref = 0.5 * qd_ref * 0.25 + qd_ref * (t - 0.25);
      }
      const double u = use_ff ? with_feedforward(pid, ff, q_ref, qdr, qddr, plant.q, dt)
                              : pid.step(q_ref, plant.q, dt);
      plant.step(u, dt);
      if (k > 400) max_err = std::max(max_err, std::fabs(q_ref - plant.q));
    }
    return max_err;
  };
  const double with = run(true);
  const double without = run(false);
  CHECK(with < without);
  CHECK(with < 0.05);
}
