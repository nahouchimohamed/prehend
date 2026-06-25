#include "doctest/doctest.h"
#include "prehend/collision/validate.hpp"
using namespace prehend::collision;
using prehend::kinematics::Joints;

TEST_CASE("trajectory validation against shelf and tote geometry") {
  std::vector<Joints> path = {{0.2, 0.5, 0.1, 0}, {0.3, 0.4, 0.1, 0}, {0.4, 0.3, 0.1, 0}};
  std::vector<Aabb> obs = {{0.8, 0.9, 0.8, 0.9, 0, 0.3}};
  CHECK(validate_trajectory(path, obs, 0.005));
  obs.push_back({0.1, 0.6, -0.05, 0.05, 0.05, 0.15});
  CHECK_FALSE(validate_trajectory(path, obs, 0.05));
}
