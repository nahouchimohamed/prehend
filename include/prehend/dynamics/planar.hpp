#pragma once

#include <cmath>

namespace prehend {
namespace dynamics {

struct LinkParams {
  double l1 = 0.325;
  double l2 = 0.275;
  double m1 = 2.5;
  double m2 = 1.8;
  double lc1 = 0.325 * 0.5;
  double lc2 = 0.275 * 0.5;
  double I1 = 0.04;
  double I2 = 0.025;
};

struct FrictionParams {
  double Fc1 = 0.05;
  double Fc2 = 0.04;
  double B1 = 0.02;
  double B2 = 0.015;
  double eps = 0.01;
};

struct VerticalParams {
  double m_z = 1.2;
  double g = 9.81;
  double Fc = 0.1;
  double B = 0.05;
  double eps = 0.01;
};

struct WristParams {
  double J4 = 0.002;
  double B4 = 0.001;
  double Fc4 = 0.005;
  double eps = 0.01;
};

inline double friction(double qd, double Fc, double B, double eps) {
  return Fc * std::tanh(qd / eps) + B * qd;
}

struct MassTerms {
  double a = 0.0;
  double b = 0.0;
  double d = 0.0;
  double h = 0.0;
};

inline MassTerms mass_terms(const LinkParams& p, double q2, double mp = 0.0) {
  MassTerms t;
  t.a = p.I1 + p.I2 + p.m1 * p.lc1 * p.lc1 + p.m2 * (p.l1 * p.l1 + p.lc2 * p.lc2);
  t.b = p.m2 * p.l1 * p.lc2;
  t.d = p.I2 + p.m2 * p.lc2 * p.lc2;
  t.a += mp * (p.l1 * p.l1 + p.l2 * p.l2);
  t.b += mp * p.l1 * p.l2;
  t.d += mp * p.l2 * p.l2;
  t.h = t.b * std::sin(q2);
  return t;
}

inline void mass_matrix(const LinkParams& p, double q2, double mp,
                        double& M11, double& M12, double& M22) {
  const MassTerms t = mass_terms(p, q2, mp);
  const double c2 = std::cos(q2);
  M11 = t.a + 2.0 * t.b * c2;
  M12 = t.d + t.b * c2;
  M22 = t.d;
}

inline void coriolis(const LinkParams& p, double q2, double qd1, double qd2, double mp,
                     double& C11, double& C12, double& C21, double& C22) {
  const MassTerms t = mass_terms(p, q2, mp);
  C11 = -t.h * qd2;
  C12 = -t.h * (qd1 + qd2);
  C21 = t.h * qd1;
  C22 = 0.0;
}

inline void inverse_dynamics(const LinkParams& p, const FrictionParams& f, double mp,
                             double q2, double qd1, double qd2, double qdd1, double qdd2,
                             double& tau1, double& tau2) {
  double M11, M12, M22;
  mass_matrix(p, q2, mp, M11, M12, M22);
  double C11, C12, C21, C22;
  coriolis(p, q2, qd1, qd2, mp, C11, C12, C21, C22);
  tau1 = M11 * qdd1 + M12 * qdd2 + C11 * qd1 + C12 * qd2 + friction(qd1, f.Fc1, f.B1, f.eps);
  tau2 = M12 * qdd1 + M22 * qdd2 + C21 * qd1 + C22 * qd2 + friction(qd2, f.Fc2, f.B2, f.eps);
}

inline double vertical_torque(const VerticalParams& v, double zdd, double zd) {
  return v.m_z * (zdd + v.g) + friction(zd, v.Fc, v.B, v.eps);
}

inline double wrist_torque(const WristParams& w, double qdd4, double qd4, double payload_inertia = 0.0) {
  return (w.J4 + payload_inertia) * qdd4 + friction(qd4, w.Fc4, w.B4, w.eps);
}

}  // namespace dynamics
}  // namespace prehend
