#include "doctest/doctest.h"
#include "prehend/jobs/preempt.hpp"
using namespace prehend::jobs;

TEST_CASE("preemption and resume keep slot assignments consistent") {
  JobQueue jq;
  QueuedJob low; low.id = "low"; low.priority = 1; low.state = JobState::Running; low.next_index = 7;
  jq.q.push_back(low);
  QueuedJob high; high.id = "high"; high.priority = 3;
  preempt_at_boundary(jq, high);
  // finish high
  for (auto& j : jq.q) if (j.id == "high") j.state = JobState::Done;
  for (auto& j : jq.q) if (j.id == "low") {
    CHECK(j.state == JobState::Paused);
    CHECK(j.next_index == 7);
    j.state = JobState::Running;
  }
  CHECK(jq.resume() == false);  // already running after manual resume
}
