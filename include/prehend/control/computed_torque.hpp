#pragma once

#include "prehend/dynamics/planar.hpp"

namespace prehend {
namespace control {

struct ComputedTorqueGains {
  double kp1 = 80.0;
  double kd1 = 18.0;
  double kp2 = 60.0;
  double kd2 = 14.0;
};

struct ComputedTorque {
  dynamics::LinkParams links;
  dynamics::FrictionParams friction_p;
  ComputedTorqueGains gains;
  double mp = 0.0;

  void torques(double q1, double q2, double qd1, double qd2,
               double q1_ref, double q2_ref, double qd1_ref, double qd2_ref,
               double qdd1_ref, double qdd2_ref, double& tau1, double& tau2) const {
    const double a1 = qdd1_ref + gains.kd1 * (qd1_ref - qd1) + gains.kp1 * (q1_ref - q1);
    const double a2 = qdd2_ref + gains.kd2 * (qd2_ref - qd2) + gains.kp2 * (q2_ref - q2);
    double M11, M12, M22;
    dynamics::mass_matrix(links, q2, mp, M11, M12, M22);
    double C11, C12, C21, C22;
    dynamics::coriolis(links, q2, qd1, qd2, mp, C11, C12, C21, C22);
    tau1 = M11 * a1 + M12 * a2 + C11 * qd1 + C12 * qd2 +
           dynamics::friction(qd1, friction_p.Fc1, friction_p.B1, friction_p.eps);
    tau2 = M12 * a1 + M22 * a2 + C21 * qd1 + C22 * qd2 +
           dynamics::friction(qd2, friction_p.Fc2, friction_p.B2, friction_p.eps);
  }
};

}  // namespace control
}  // namespace prehend
