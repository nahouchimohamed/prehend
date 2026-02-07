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

}  // namespace dynamics
}  // namespace prehend
