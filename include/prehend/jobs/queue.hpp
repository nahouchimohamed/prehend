#pragma once

#include "prehend/cell/job.hpp"
#include "prehend/vision/vision.hpp"

#include <algorithm>

#include <deque>
#include <string>

namespace prehend {
namespace jobs {

enum class JobState { Queued, Running, Paused, Done, Failed, Cancelled };

struct QueuedJob {
  std::string id;
  int priority = 0;
  JobState state = JobState::Queued;
  cell::JobSummary summary;
  std::vector<vision::Detection> detections;
  int next_index = 0;
};

struct JobQueue {
  std::deque<QueuedJob> q;

  void enqueue(QueuedJob job) {
    q.push_back(std::move(job));
    std::stable_sort(q.begin(), q.end(), [](const QueuedJob& a, const QueuedJob& b) {
      return a.priority > b.priority;
    });
  }

  QueuedJob* current() {
    for (auto& j : q) if (j.state == JobState::Running || j.state == JobState::Paused) return &j;
    for (auto& j : q) if (j.state == JobState::Queued) return &j;
    return nullptr;
  }

  bool pause() {
    auto* j = current();
    if (!j || j->state != JobState::Running) return false;
    j->state = JobState::Paused;
    return true;
  }

  bool resume() {
    auto* j = current();
    if (!j || j->state != JobState::Paused) return false;
    j->state = JobState::Running;
    return true;
  }

  bool cancel(const std::string& id) {
    for (auto& j : q) if (j.id == id && j.state != JobState::Done) {
      j.state = JobState::Cancelled;
      return true;
    }
    return false;
  }
};

}  // namespace jobs
}  // namespace prehend
