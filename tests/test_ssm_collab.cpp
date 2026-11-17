#include "doctest/doctest.h"
#include "prehend/safety/ssm.hpp"
using prehend::safety::SpeedSeparation;
TEST_CASE("collaborative mode speed caps by proximity zone") {
  SpeedSeparation s; s.collab = true; s.proximity_mm = 900;
  CHECK(s.tcp_cap_mps() == doctest::Approx(0.25));
}


