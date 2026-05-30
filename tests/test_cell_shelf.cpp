#include "doctest/doctest.h"
#include "prehend/cell/shelf.hpp"
using prehend::cell::Shelf;

TEST_CASE("shelf slot grid placement") {
  Shelf s;
  s.origin_x_mm = 10;
  s.origin_y_mm = 20;
  s.pitch_x_mm = 50;
  s.pitch_y_mm = 60;
  s.rows = 2;
  s.cols = 3;
  CHECK(s.slot_count() == 6);
  auto xy = s.slot_xy(4);  // row1 col1
  CHECK(xy.first == doctest::Approx(60.0));
  CHECK(xy.second == doctest::Approx(80.0));
}
