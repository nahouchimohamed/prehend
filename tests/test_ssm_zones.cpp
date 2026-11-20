#include "doctest/doctest.h"
#include "prehend/safety/ssm.hpp"
using prehend::safety::SpeedSeparation;
TEST_CASE("zone transitions never exceed the zone cap") {
  SpeedSeparation s; s.collab = true;
  for (double d = 2000; d >= 0; d -= 50) {
    s.proximity_mm = d;
    if (d >= 600 && d < 1200) CHECK(s.tcp_cap_mps() <= 0.25 + 1e-12);
    if (d < 600) CHECK(s.scale() == doctest::Approx(0.0));
  }
}


