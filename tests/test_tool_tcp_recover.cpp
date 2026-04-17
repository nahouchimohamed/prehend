#include "doctest/doctest.h"
#include "prehend/tool/tcp.hpp"
#include <cmath>
using prehend::tool::FlangePose;
using prehend::tool::calibrate_tcp;

TEST_CASE("tcp calibration recovers a known offset") {
  const double tx = -8.0, ty = 12.5;
  const double Px = 0.0, Py = 0.0;
  std::vector<FlangePose> poses;
  for (int i = 0; i < 5; ++i) {
    const double yaw = 0.2 + i * 0.5;
    const double c = std::cos(yaw), s = std::sin(yaw);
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
  CHECK(r.P.x == doctest::Approx(0.0).epsilon(1e-6));
}
