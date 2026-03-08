#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <thread>

namespace prehend {
namespace scheduler {

struct Clock {
  virtual ~Clock() = default;
  virtual int64_t now_ns() const = 0;
  virtual void sleep_until_ns(int64_t t_ns) = 0;
};

struct ManualClock final : Clock {
  int64_t t = 0;
  int64_t now_ns() const override { return t; }
  void sleep_until_ns(int64_t t_ns) override {
    if (t_ns > t) t = t_ns;
  }
  void advance_ns(int64_t dt) { t += dt; }
};

struct SteadyClock final : Clock {
  using clock = std::chrono::steady_clock;
  clock::time_point origin = clock::now();
  int64_t now_ns() const override {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(clock::now() - origin).count();
  }
  void sleep_until_ns(int64_t t_ns) override {
    const auto target = origin + std::chrono::nanoseconds(t_ns);
    std::this_thread::sleep_until(target);
  }
};

struct CyclicExecutive {
  int64_t period_ns;
  Clock& clock;
  int64_t next_ns = 0;
  int overruns = 0;
  int ticks = 0;
  double max_jitter_ns = 0.0;
  double sum_jitter_ns = 0.0;

  CyclicExecutive(int64_t period_ns_, Clock& clock_)
      : period_ns(period_ns_), clock(clock_), next_ns(clock_.now_ns() + period_ns_) {}

  // returns true if the tick should run; advances schedule
  bool wait_next() {
    clock.sleep_until_ns(next_ns);
    const int64_t now = clock.now_ns();
    const double jitter = static_cast<double>(now - next_ns);
    if (jitter > 0.1 * static_cast<double>(period_ns)) ++overruns;
    max_jitter_ns = std::max(max_jitter_ns, std::fabs(jitter));
    sum_jitter_ns += std::fabs(jitter);
    ++ticks;
    next_ns += period_ns;
    return true;
  }

  double mean_jitter_ns() const {
    return ticks == 0 ? 0.0 : sum_jitter_ns / static_cast<double>(ticks);
  }
};

}  // namespace scheduler
}  // namespace prehend
