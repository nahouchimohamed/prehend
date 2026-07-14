#include "doctest/doctest.h"
#include "prehend/cell/payload_limits.hpp"
#include "prehend/trajectory/overlap.hpp"
using prehend::trajectory::overlap_moves;

TEST_CASE("overlapped moves cut cycle time without limit violations") {
  const double Ta = 1.2, Tb = 1.0;
  auto stop = overlap_moves(Ta, Tb, 0.0);
  auto blend = overlap_moves(Ta, Tb, 0.3);
  CHECK(blend.total_time < stop.total_time);
  CHECK(blend.overlap <= 0.3 * std::min(Ta, Tb) + 1e-9);
}
