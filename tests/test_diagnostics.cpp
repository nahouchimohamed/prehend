#include "doctest/doctest.h"
#include "prehend/diagnostics/counters.hpp"
using prehend::diagnostics::Counters;

TEST_CASE("cycle counters, uptime and mtbf statistics") {
  Counters c;
  c.on_cycle(1.0);
  c.on_cycle(1.0);
  c.on_fault();
  c.on_cycle(1.0);
  CHECK(c.cycles == 3);
  CHECK(c.mtbf_s == doctest::Approx(3.0));
}
