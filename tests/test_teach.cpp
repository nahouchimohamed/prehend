#include "doctest/doctest.h"
#include "prehend/teach/teach.hpp"
using prehend::kinematics::Joints;
using prehend::teach::TeachStore;

TEST_CASE("teach point store with named poses") {
  TeachStore s;
  s.set("home", {0, 0, 0, 0});
  s.set("pick", {0.2, 0.5, 0.1, 0});
  Joints q;
  REQUIRE(s.get("pick", q));
  CHECK(q.t1 == doctest::Approx(0.2));
  auto j = s.to_json();
  auto s2 = TeachStore::from_json(j);
  REQUIRE(s2.get("home", q));
}
