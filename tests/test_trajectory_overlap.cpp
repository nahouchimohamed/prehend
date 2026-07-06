#include "doctest/doctest.h"
#include "prehend/trajectory/overlap.hpp"
using prehend::trajectory::overlap_moves;

TEST_CASE("overlapped moves with sampled limit verification") {
  auto r = overlap_moves(1.0, 1.0, 0.3);
  CHECK(r.blended);
  CHECK(r.total_time < 2.0);
  CHECK(r.overlap > 0.0);
  auto stop = overlap_moves(0.2, 0.2, 0.9);
  CHECK(stop.total_time <= 0.4 + 1e-9);
}
