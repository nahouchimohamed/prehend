#include "doctest/doctest.h"
#include "prehend/jobs/preempt.hpp"
using namespace prehend::jobs;

TEST_CASE("higher priority jobs preempt at item boundaries") {
  JobQueue jq;
  QueuedJob low; low.id = "low"; low.priority = 1; low.state = JobState::Running; low.next_index = 3;
  jq.q.push_back(low);
  QueuedJob high; high.id = "high"; high.priority = 9;
  CHECK(preempt_at_boundary(jq, high));
  bool found_paused = false;
  for (auto& j : jq.q) if (j.id == "low") { CHECK(j.state == JobState::Paused); CHECK(j.next_index == 3); found_paused = true; }
  CHECK(found_paused);
}
