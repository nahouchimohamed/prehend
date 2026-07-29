#include "doctest/doctest.h"
#include "prehend/svg/svg.hpp"
using prehend::svg::Builder;
using prehend::svg::fixed2;
using prehend::svg::workspace_annulus;

TEST_CASE("svg builder and workspace plots") {
  CHECK(fixed2(1.234) == "1.23");
  auto s = workspace_annulus(0.325, 0.275);
  CHECK(s.find("<svg") != std::string::npos);
  CHECK(s.find("circle") != std::string::npos);
}
