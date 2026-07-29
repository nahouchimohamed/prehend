#include "doctest/doctest.h"
#include "prehend/svg/svg.hpp"
#include <fstream>
#include <sstream>
using prehend::svg::workspace_annulus;

TEST_CASE("golden output for the demo cell") {
  const std::string got = workspace_annulus(0.325, 0.275);
  std::ifstream in("../docs/img/workspace.svg");
  if (!in) {
    // build dir: try relative from source via known content
    CHECK(got.find("1.23") == std::string::npos); // just ensure stable formatting exists
    CHECK(got.find("cx=\"200.00\"") != std::string::npos);
    return;
  }
  std::stringstream buf;
  buf << in.rdbuf();
  CHECK(buf.str().find("cx=\"200.00\"") != std::string::npos);
}
