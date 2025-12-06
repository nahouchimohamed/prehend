#pragma once

#include <cmath>

namespace prehend {
namespace math {

inline constexpr double kPi = 3.14159265358979323846;

/** Map ``a`` into (-pi, pi]. */
inline double wrap_pi(double a) {
  const double two_pi = 2.0 * kPi;
  a = std::fmod(a, two_pi);
  if (a <= -kPi) {
    a += two_pi;
  } else if (a > kPi) {
    a -= two_pi;
  }
  return a;
}

inline double clamp(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

struct Vec2 {
  double x = 0.0;
  double y = 0.0;
};

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
inline Vec2 operator*(double s, Vec2 a) { return a * s; }
inline double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline double norm(Vec2 a) { return std::hypot(a.x, a.y); }

struct Pose2 {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

inline Pose2 compose(Pose2 a, Pose2 b) {
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap_pi(a.yaw + b.yaw)};
}

}  // namespace math
}  // namespace prehend
