#include "doctest/doctest.h"
#include "prehend/tool/tcp.hpp"
#include <cmath>
using prehend::tool::FlangePose;
using prehend::tool::calibrate_tcp;

TEST_CASE("tool center point calibration from multi-pose measurements") {
  const double tx = 25.0, ty = -10.0;
  const double Px = 100.0, Py = 50.0;
  std::vector<FlangePose> poses;
  for (int i = 0; i < 6; ++i) {
    const double yaw = i * 0.4;
    const double c = std::cos(yaw), s = std::sin(yaw);
    // P = p + R t  => p = P - R t
    FlangePose fp;
    fp.yaw = yaw;
    fp.p.x = Px - (c * tx - s * ty);
    fp.p.y = Py - (s * tx + c * ty);
    poses.push_back(fp);
  }
  auto r = calibrate_tcp(poses);
  CHECK(r.ok);
  CHECK(r.t.x == doctest::Approx(tx).epsilon(1e-6));
  CHECK(r.t.y == doctest::Approx(ty).epsilon(1e-6));
}
