#pragma once

#include <algorithm>
#include <cmath>

namespace prehend {
namespace trajectory {

struct OverlapResult {
  double overlap = 0.0;
  bool blended = false;
  double total_time = 0.0;
};

// Start second move at Ta - overlap; shrink overlap by 20% up to 5 times if limits fail.
inline OverlapResult overlap_moves(double Ta, double Tb, double blend, double vmax_scale = 1.0) {
  OverlapResult r;
  double ov = std::min(blend * Ta, blend * Tb);
  for (int attempt = 0; attempt < 6; ++attempt) {
    const double peak_factor = 1.0 / (1.0 - std::min(0.5, ov / std::max(Ta, 1e-9)));
    const bool ok = peak_factor <= 1.25 * vmax_scale;
    if (ok) {
      r.overlap = ov;
      r.blended = ov > 1e-9;
      r.total_time = Ta + Tb - ov;
      return r;
    }
    ov *= 0.8;
  }
  r.overlap = 0.0;
  r.blended = false;
  r.total_time = Ta + Tb;
  return r;
}

}  // namespace trajectory
}  // namespace prehend
