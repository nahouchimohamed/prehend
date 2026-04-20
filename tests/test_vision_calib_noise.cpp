#include "doctest/doctest.h"
#include "prehend/vision/vision.hpp"
#include <cmath>
#include <random>
using prehend::math::Vec2;
using prehend::vision::calibrate_camera_robot;

TEST_CASE("calibration recovers a known transform under noise") {
  const double th = -0.15, tx = 12.0, ty = 33.0;
  const double ct = std::cos(th), st = std::sin(th);
  std::mt19937 rng(42);
  std::normal_distribution<double> noise(0.0, 0.2);
  std::vector<Vec2> cam, robot;
  for (int i = 0; i < 8; ++i) {
    Vec2 c{20.0 * i, 10.0 * (i % 3)};
    cam.push_back(c);
    robot.push_back({ct * c.x - st * c.y + tx + noise(rng), st * c.x + ct * c.y + ty + noise(rng)});
  }
  auto r = calibrate_camera_robot(cam, robot, 2.0);
  CHECK(r.ok);
  CHECK(r.theta == doctest::Approx(th).epsilon(0.05));
  CHECK(r.tx == doctest::Approx(tx).epsilon(1.0));
}
