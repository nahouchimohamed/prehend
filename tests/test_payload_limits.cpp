#include "doctest/doctest.h"
#include "prehend/cell/payload_limits.hpp"
using prehend::catalog::Item;
using prehend::cell::effective_amax;
using prehend::cell::payload_accel_scale;

TEST_CASE("payload-aware speed limits from the catalog") {
  CHECK(payload_accel_scale(0.0, false) == doctest::Approx(1.0));
  CHECK(payload_accel_scale(2.0, false) == doctest::Approx(0.5));
  Item fragile;
  fragile.mass_kg = 0.0;
  fragile.fragile = true;
  fragile.speed_scale = 1.0;
  CHECK(effective_amax(2.0, fragile) == doctest::Approx(1.0));
}
