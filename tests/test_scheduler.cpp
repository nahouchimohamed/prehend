#include "doctest/doctest.h"
#include "prehend/scheduler/cyclic.hpp"
using prehend::scheduler::CyclicExecutive;
using prehend::scheduler::ManualClock;

TEST_CASE("cyclic executive with manual clock") {
  ManualClock clock;
  CyclicExecutive exec(1'000'000, clock);  // 1 ms
  for (int i = 0; i < 10; ++i) {
    exec.wait_next();
  }
  CHECK(exec.ticks == 10);
  CHECK(exec.overruns == 0);
}

TEST_CASE("overrun detection and jitter statistics") {
  ManualClock clock;
  CyclicExecutive exec(1'000'000, clock);
  exec.wait_next();
  // slip the clock so next wait sees a late arrival
  clock.advance_ns(500'000);
  exec.wait_next();
  // force a large overrun: jump past deadline by 20% of period
  clock.t = exec.next_ns + 200'000;
  exec.wait_next();
  CHECK(exec.overruns >= 1);  // late by more than 10% of period
  CHECK(exec.max_jitter_ns > 0.0);
  CHECK(exec.mean_jitter_ns() > 0.0);
}
