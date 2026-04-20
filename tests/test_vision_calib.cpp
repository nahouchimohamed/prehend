#include "doctest/doctest.h"
#include "prehend/vision/vision.hpp"
#include <cmath>
#include <random>
using prehend::math::Vec2;
using prehend::vision::calibrate_camera_robot;

TEST_CASE("camera to robot rigid transform from point pairs") {
  const double th = 0.3, tx = 40.0, ty = -15.0;
  const double ct = std::cos(th), st = std::sin(th);
  std::vector<Vec2> cam = {{0, 0}, {100, 0}, {0, 80}, {50, 40}};
  std::vector<Vec2> robot;
  for (auto c : cam) robot.push_back({ct * c.x - st * c.y + tx, st * c.x + ct * c.y + ty});
  auto r = calibrate_camera_robot(cam, robot, 1.0);
  CHECK(r.ok);
  CHECK(r.theta == doctest::Approx(th).epsilon(1e-6));
  CHECK(r.tx == doctest::Approx(tx).epsilon(1e-6));
}
