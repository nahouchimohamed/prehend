#include "doctest/doctest.h"
#include "prehend/diagnostics/counters.hpp"
#include "prehend/diagnostics/store.hpp"
using prehend::diagnostics::Counters;
using prehend::diagnostics::store_payload;
using prehend::diagnostics::write_store;

TEST_CASE("persistent alarm and counter store") {
  Counters c;
  c.on_cycle(2.0);
  auto j = store_payload(c, 2001);
  CHECK(j["cycles"] == 1);
  std::string tmp;
  CHECK(write_store("diag.json", j, tmp));
  CHECK(tmp.find(".tmp") != std::string::npos);
}
