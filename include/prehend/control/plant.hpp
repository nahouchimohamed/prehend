#pragma once

namespace prehend {
namespace control {

/** Second-order joint plant: J qdd + B qd = tau */
struct JointPlant {
  double J = 0.05;
  double B = 0.1;
  double q = 0.0;
  double qd = 0.0;

  void step(double tau, double dt) {
    const double qdd = (tau - B * qd) / J;
    qd += qdd * dt;
    q += qd * dt;
  }
};

}  // namespace control
}  // namespace prehend
