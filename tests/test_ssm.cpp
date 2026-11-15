#include "doctest/doctest.h"
#include "prehend/safety/ssm.hpp"
using prehend::safety::SpeedSeparation;
using prehend::safety::StopCategory;
TEST_CASE("speed and separation monitoring from a proximity input") {
  SpeedSeparation s;
  s.proximity_mm = 1500; CHECK(s.scale() == doctest::Approx(1.0));
  s.proximity_mm = 900; CHECK(s.scale() > 0.25); CHECK(s.scale() < 1.0);
  s.proximity_mm = 500; CHECK(s.scale() == doctest::Approx(0.0));
  CHECK(s.category() == StopCategory::Stop2);
  s.proximity_mm = 200; CHECK(s.category() == StopCategory::Stop1); CHECK(s.stop1_latched);
}
