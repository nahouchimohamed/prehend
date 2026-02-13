#include "doctest/doctest.h"
#include "prehend/dynamics/planar.hpp"
#include <cmath>
using namespace prehend::dynamics;

TEST_CASE("mass matrix is symmetric positive definite over a q2 sweep") {
  LinkParams p;
  for (double q2 = -2.8; q2 <= 2.8; q2 += 0.2) {
    double M11, M12, M22;
    mass_matrix(p, q2, 0.3, M11, M12, M22);
    CHECK(M11 > 0.0);
    CHECK(M22 > 0.0);
    CHECK(M11 * M22 - M12 * M12 > 1e-9);
  }
}

TEST_CASE("skew-symmetry: qd^T (Mdot - 2C) qd is numerically zero") {
  LinkParams p;
  const double q2 = 0.7;
  const double qd1 = 0.4;
  const double qd2 = -0.3;
  const double mp = 0.2;
  const double h = 1e-6;
  double M11a, M12a, M22a, M11b, M12b, M22b;
  mass_matrix(p, q2 - 0.5 * h * qd2, mp, M11a, M12a, M22a);
  mass_matrix(p, q2 + 0.5 * h * qd2, mp, M11b, M12b, M22b);
  const double Md11 = (M11b - M11a) / h;
  const double Md12 = (M12b - M12a) / h;
  const double Md22 = (M22b - M22a) / h;
  double C11, C12, C21, C22;
  coriolis(p, q2, qd1, qd2, mp, C11, C12, C21, C22);
  const double S11 = Md11 - 2.0 * C11;
  const double S12 = Md12 - 2.0 * C12;
  const double S21 = Md12 - 2.0 * C21;
  const double S22 = Md22 - 2.0 * C22;
  const double val = qd1 * (S11 * qd1 + S12 * qd2) + qd2 * (S21 * qd1 + S22 * qd2);
  CHECK(std::fabs(val) < 1e-4);
}
