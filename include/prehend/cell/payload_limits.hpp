#pragma once

#include "prehend/catalog/catalog.hpp"

namespace prehend {
namespace cell {

inline double payload_accel_scale(double payload_kg, bool fragile) {
  double s = 1.0 / (1.0 + payload_kg / 2.0);
  if (fragile) s *= 0.5;
  return s;
}

inline double effective_amax(double amax, const catalog::Item& item) {
  return amax * payload_accel_scale(item.mass_kg, item.fragile) * item.speed_scale;
}

}  // namespace cell
}  // namespace prehend
