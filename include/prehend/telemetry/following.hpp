#pragma once

#include <array>
#include <cmath>

namespace prehend {
namespace telemetry {

struct FollowingErrorStats {
  std::array<double, 4> max_abs{{0, 0, 0, 0}};
  std::array<double, 4> rms{{0, 0, 0, 0}};
  int n = 0;
  void sample(const std::array<double, 4>& err) {
    for (int i = 0; i < 4; ++i) {
      max_abs[i] = std::max(max_abs[i], std::fabs(err[i]));
      rms[i] += err[i] * err[i];
    }
    ++n;
  }
  void finalize() {
    if (n == 0) return;
    for (int i = 0; i < 4; ++i) rms[i] = std::sqrt(rms[i] / n);
  }
};

}  // namespace telemetry
}  // namespace prehend
