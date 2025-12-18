#include "doctest/doctest.h"

#include "prehend/kinematics/scara.hpp"

#include <cmath>

using prehend::kinematics::Elbow;
using prehend::kinematics::Pose;
using prehend::kinematics::fk;
using prehend::kinematics::ik;

TEST_CASE("fk of ik stays within a nanometre over the reachable workspace") {
  int checked = 0;
  for (double x = -0.55; x <= 0.55; x += 0.05) {
    for (double y = -0.55; y <= 0.55; y += 0.05) {
      for (double yaw = -3.0; yaw <= 3.0; yaw += 1.5) {
        const Pose p{x, y, 0.08, yaw};
        for (const Elbow elbow : {Elbow::Left, Elbow::Right}) {
          const auto q = ik(p, elbow);
          if (!q) {
            continue;
          }
          const auto back = fk(*q);
          CHECK(back.x == doctest::Approx(p.x).epsilon(1e-9));
          CHECK(back.y == doctest::Approx(p.y).epsilon(1e-9));
          CHECK(back.z == doctest::Approx(p.z));
          CHECK(std::fabs(prehend::math::wrap_pi(back.yaw - p.yaw)) < 1e-9);
          ++checked;
        }
      }
    }
  }
  CHECK(checked > 200);
}
