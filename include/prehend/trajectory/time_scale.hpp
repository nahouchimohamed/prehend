#pragma once

#include "prehend/trajectory/trapezoid.hpp"

namespace prehend {
namespace trajectory {

inline double scale_to_cycle_time(Trapezoid& profile, double target_s) {
  if (profile.T <= 0) return 0;
  if (target_s <= profile.T) return profile.T;  // only slower
  const double k = target_s / profile.T;
  profile.T *= k;
  profile.ta *= k;
  profile.tc *= k;
  profile.vmax /= k;
  profile.amax /= (k * k);
  profile.vpeak /= k;
  return profile.T;
}

}  // namespace trajectory
}  // namespace prehend
