#pragma once

#include <chrono>
#include <cstdint>

namespace prehend {
namespace diagnostics {

struct Counters {
  std::uint64_t cycles = 0;
  std::uint64_t faults = 0;
  double uptime_s = 0.0;
  double mtbf_s = 0.0;
  void on_cycle(double dt) {
    ++cycles;
    uptime_s += dt;
    mtbf_s = faults == 0 ? uptime_s : uptime_s / static_cast<double>(faults);
  }
  void on_fault() { ++faults; }
};

}  // namespace diagnostics
}  // namespace prehend
