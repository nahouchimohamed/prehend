#pragma once

#include "prehend/jobs/queue.hpp"

namespace prehend {
namespace jobs {

// Higher priority job preempts at item boundaries; paused job keeps slot assignments.
inline bool preempt_at_boundary(JobQueue& jq, QueuedJob& incoming) {
  auto* cur = jq.current();
  if (!cur || cur->state != JobState::Running) {
    incoming.state = JobState::Running;
    jq.enqueue(incoming);
    return true;
  }
  if (incoming.priority <= cur->priority) {
    jq.enqueue(incoming);
    return false;
  }
  cur->state = JobState::Paused;
  incoming.state = JobState::Running;
  jq.enqueue(incoming);
  return true;
}

}  // namespace jobs
}  // namespace prehend
