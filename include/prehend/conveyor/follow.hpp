#pragma once

#include "prehend/conveyor/conveyor.hpp"
#include "prehend/kinematics/scara.hpp"

#include <optional>

namespace prehend {
namespace conveyor {

struct FollowTarget {
  MovingItem item;
  double vb = 0.1;
  kinematics::Elbow elbow = kinematics::Elbow::Left;

  std::optional<kinematics::Joints> sample(double t) const {
    kinematics::Pose p;
    p.x = item.pose_x(t, vb);
    p.y = item.y;
    p.z = item.z;
    p.yaw = 0.0;
    return kinematics::ik(p, elbow);
  }
};

}  // namespace conveyor
}  // namespace prehend
