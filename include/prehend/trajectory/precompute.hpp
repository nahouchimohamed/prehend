#pragma once

#include "prehend/trajectory/cartesian.hpp"

namespace prehend {
namespace trajectory {

// Precompute cartesian samples once per move (cache the CartLineResult).
inline CartLineResult precompute_cartesian(const kinematics::Pose& a, const kinematics::Pose& b,
                                           kinematics::Elbow elbow, double vmax, double amax,
                                           double dt = 0.001) {
  return cartesian_line(a, b, elbow, vmax, amax, dt);
}

}  // namespace trajectory
}  // namespace prehend
