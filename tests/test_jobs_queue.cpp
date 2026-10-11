#include "doctest/doctest.h"
#include "prehend/jobs/queue.hpp"
using prehend::jobs::JobQueue;
using prehend::jobs::JobState;
using prehend::jobs::QueuedJob;

TEST_CASE("job queue with priorities, pause, resume and cancel") {
  JobQueue jq;
  QueuedJob a; a.id = "a"; a.priority = 1;
  QueuedJob b; b.id = "b"; b.priority = 5;
  jq.enqueue(a);
  jq.enqueue(b);
  CHECK(jq.q.front().id == "b");
  jq.q.front().state = JobState::Running;
  CHECK(jq.pause());
  CHECK(jq.resume());
  CHECK(jq.cancel("a"));
}
