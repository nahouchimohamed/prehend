#pragma once
#include "prehend/safety/safety.hpp"
#include <algorithm>
#include <cmath>
namespace prehend { namespace safety {
struct SpeedSeparation {
  double proximity_mm = 2000.0;
  bool collab = false;
  bool stop1_latched = false;
  double scale() const {
    if (stop1_latched) return 0.0;
    if (proximity_mm >= 1200.0) return 1.0;
    if (proximity_mm >= 600.0) {
      const double t = (proximity_mm - 600.0) / 600.0;
      return 0.25 + 0.75 * t;
    }
    return 0.0;
  }
  StopCategory category() {
    if (proximity_mm < 300.0) { stop1_latched = true; return StopCategory::Stop1; }
    if (proximity_mm < 600.0) return StopCategory::Stop2;
    return StopCategory::Stop2;
  }
  double tcp_cap_mps() const {
    if (collab && proximity_mm < 1200.0 && proximity_mm >= 600.0) return 0.25;
    return 1e9;
  }
};
}} 
