#include "doctest/doctest.h"
#include "prehend/alarms/alarms.hpp"
using prehend::alarms::History;
using prehend::alarms::by_code;

TEST_CASE("fault code catalog and alarm history") {
  CHECK(by_code(2001).name == "GraspFailed");
  History h;
  for (int i = 0; i < 300; ++i) h.push(by_code(1001));
  CHECK(h.count == 256);
  CHECK(h.latest().code == 1001);
}
