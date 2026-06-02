#include "doctest/doctest.h"
#include "prehend/telemetry/telemetry.hpp"
#include <sstream>
using prehend::cell::ItemResult;
using prehend::cell::JobSummary;
using prehend::telemetry::summary_json;
using prehend::telemetry::write_cycle;

TEST_CASE("jsonl cycle log and summary statistics") {
  std::ostringstream os;
  ItemResult ir;
  ir.item = "pet_500";
  ir.slot = 0;
  ir.ok = true;
  ir.cycle_s = 1.2;
  write_cycle(os, ir);
  CHECK(os.str().find("pet_500") != std::string::npos);
  JobSummary s;
  s.picks = 3;
  s.mean_cycle_s = 1.1;
  s.picks_per_min = 50;
  auto j = summary_json(s);
  CHECK(j["picks"] == 3);
}
