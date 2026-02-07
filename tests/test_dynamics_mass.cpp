#include "doctest/doctest.h"
#include "prehend/dynamics/planar.hpp"
using prehend::dynamics::LinkParams;
using prehend::dynamics::coriolis;
using prehend::dynamics::mass_matrix;

TEST_CASE("planar two-link mass matrix and coriolis compile") {
  LinkParams p;
  double M11, M12, M22;
  mass_matrix(p, 0.5, 0.0, M11, M12, M22);
  CHECK(M11 > M22);
  double C11, C12, C21, C22;
  coriolis(p, 0.5, 0.1, -0.2, 0.0, C11, C12, C21, C22);
  CHECK(C22 == doctest::Approx(0.0));
}
