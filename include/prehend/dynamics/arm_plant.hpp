#pragma once

#include "prehend/dynamics/planar.hpp"

namespace prehend {
namespace dynamics {

struct ArmState {
  double q1 = 0.0;
  double q2 = 0.0;
  double qd1 = 0.0;
  double qd2 = 0.0;
};

struct ArmPlant {
  LinkParams links;
  FrictionParams friction_p;
  double mp = 0.0;
  ArmState s;

  void step(double tau1, double tau2, double dt) {
    double M11, M12, M22;
    mass_matrix(links, s.q2, mp, M11, M12, M22);
    double C11, C12, C21, C22;
    coriolis(links, s.q2, s.qd1, s.qd2, mp, C11, C12, C21, C22);
    const double rhs1 = tau1 - (C11 * s.qd1 + C12 * s.qd2) - friction(s.qd1, friction_p.Fc1, friction_p.B1, friction_p.eps);
    const double rhs2 = tau2 - (C21 * s.qd1 + C22 * s.qd2) - friction(s.qd2, friction_p.Fc2, friction_p.B2, friction_p.eps);
    const double det = M11 * M22 - M12 * M12;
    const double qdd1 = (M22 * rhs1 - M12 * rhs2) / det;
    const double qdd2 = (-M12 * rhs1 + M11 * rhs2) / det;
    // semi-implicit Euler
    s.qd1 += qdd1 * dt;
    s.qd2 += qdd2 * dt;
    s.q1 += s.qd1 * dt;
    s.q2 += s.qd2 * dt;
  }
};

}  // namespace dynamics
}  // namespace prehend
