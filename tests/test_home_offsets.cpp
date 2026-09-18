#include "doctest/doctest.h"
#include "prehend/cell/home_offsets.hpp"
using prehend::cell::HomeOffsets;

TEST_CASE("axis home offsets persisted to disk") {
  HomeOffsets o{0.01, -0.02, 0.001, 0.0};
  auto o2 = HomeOffsets::from_json(o.to_json());
  CHECK(o2.t1 == doctest::Approx(0.01));
  CHECK(o2.t2 == doctest::Approx(-0.02));
}
