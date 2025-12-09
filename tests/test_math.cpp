#include "doctest/doctest.h"

#include "prehend/math/math.hpp"

using prehend::math::Pose2;
using prehend::math::Vec2;
using prehend::math::clamp;
using prehend::math::compose;
using prehend::math::cross;
using prehend::math::dot;
using prehend::math::kPi;
using prehend::math::norm;
using prehend::math::wrap_pi;

TEST_CASE("wrap_pi maps every angle into (-pi, pi]") {
  CHECK(wrap_pi(0.0) == doctest::Approx(0.0));
  CHECK(wrap_pi(kPi) == doctest::Approx(kPi));
  CHECK(wrap_pi(-kPi) == doctest::Approx(kPi));  // -pi and +pi are the same angle
  CHECK(wrap_pi(3.0 * kPi) == doctest::Approx(kPi));
  CHECK(wrap_pi(-3.0 * kPi / 2.0) == doctest::Approx(kPi / 2.0));
}

TEST_CASE("clamp keeps a value inside its bounds") {
  CHECK(clamp(0.5, 0.0, 1.0) == 0.5);
  CHECK(clamp(-1.0, 0.0, 1.0) == 0.0);
  CHECK(clamp(2.0, 0.0, 1.0) == 1.0);
}

TEST_CASE("vectors add, scale and measure length") {
  const Vec2 a{3.0, 4.0};
  const Vec2 b{1.0, -1.0};
  CHECK(norm(a) == doctest::Approx(5.0));
  CHECK(dot(a, b) == doctest::Approx(-1.0));
  CHECK(cross(a, b) == doctest::Approx(-7.0));
  CHECK((a + b).x == doctest::Approx(4.0));
  CHECK((a * 2.0).y == doctest::Approx(8.0));
}

TEST_CASE("pose compose applies the second pose in the first frame") {
  const Pose2 a{1.0, 0.0, kPi / 2.0};
  const Pose2 b{1.0, 0.0, 0.0};
  const Pose2 c = compose(a, b);
  CHECK(c.x == doctest::Approx(1.0));
  CHECK(c.y == doctest::Approx(1.0));
  CHECK(c.yaw == doctest::Approx(kPi / 2.0));
}
