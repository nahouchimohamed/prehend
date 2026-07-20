#include "doctest/doctest.h"
#include "prehend/svg/plots.hpp"
using prehend::cell::Shelf;
using prehend::svg::path_shelf_clearance;

TEST_CASE("path, shelf and clearance plots") {
  Shelf s;
  s.rows = 2;
  s.cols = 2;
  auto svg = path_shelf_clearance(s, {{10, 10}, {40, 20}, {80, 30}});
  CHECK(svg.find("rect") != std::string::npos);
  CHECK(svg.find("path") != std::string::npos);
}
