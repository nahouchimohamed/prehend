#include "doctest/doctest.h"
#include "prehend/cell/job.hpp"
using namespace prehend::cell;

TEST_CASE("recovery policies per fault class") {
  RecoveryPolicy p;
  p.by_code[2001] = "skip_item";
  p.by_code[1003] = "skip_item";
  p.by_code[2002] = "retry:2";
  p.by_code[4001] = "abort_job";
  CHECK(p.get(2001) == "skip_item");
  CHECK(p.get(9999) == "abort_job");
  CHECK(p.get(2002) == "retry:2");
}
