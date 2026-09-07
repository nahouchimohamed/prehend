#pragma once

#include "prehend/kinematics/scara.hpp"

#include <cmath>

namespace prehend {
namespace teach {

struct JogLimits {
  double speed_scale = 0.2;
  double margin = 0.05;
};

inline bool jog_step(kinematics::Joints& q, const kinematics::Joints& dq, const kinematics::JointLimits& lim,
                     JogLimits jl = {}) {
  kinematics::Joints nq = q;
  nq.t1 += dq.t1 * jl.speed_scale;
  nq.t2 += dq.t2 * jl.speed_scale;
  nq.z += dq.z * jl.speed_scale;
  nq.t4 += dq.t4 * jl.speed_scale;
  if (nq.t1 < lim.t1_min + jl.margin || nq.t1 > lim.t1_max - jl.margin) return false;
  if (nq.t2 < lim.t2_min + jl.margin || nq.t2 > lim.t2_max - jl.margin) return false;
  if (nq.z < lim.z_min + jl.margin || nq.z > lim.z_max - jl.margin) return false;
  double scale = 1.0;
  if (std::fabs(std::sin(nq.t2)) < 0.05) scale = 0.2;
  q.t1 += dq.t1 * jl.speed_scale * scale;
  q.t2 += dq.t2 * jl.speed_scale * scale;
  q.z += dq.z * jl.speed_scale * scale;
  q.t4 += dq.t4 * jl.speed_scale * scale;
  return true;
}

}  // namespace teach
}  // namespace prehend
