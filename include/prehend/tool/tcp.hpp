#pragma once

#include "prehend/math/math.hpp"

#include <cmath>
#include <vector>

namespace prehend {
namespace tool {

struct FlangePose {
  math::Vec2 p;     // flange xy in mm
  double yaw = 0.0; // flange rotation
};

struct TcpResult {
  math::Vec2 t{0, 0};  // tool offset in flange frame (mm)
  math::Vec2 P{0, 0};  // fixed point
  double rms_mm = 0.0;
  bool ok = false;
};

inline TcpResult calibrate_tcp(const std::vector<FlangePose>& poses) {
  TcpResult r;
  if (poses.size() < 4) return r;
  // (p_i - p_0) + (R_i - R_0) t = 0  =>  (R_i - R_0) t = (p_0 - p_i)
  // R = [[c,-s],[s,c]]
  double A11 = 0, A12 = 0, A22 = 0, b1 = 0, b2 = 0;
  const auto& p0 = poses[0];
  const double c0 = std::cos(p0.yaw), s0 = std::sin(p0.yaw);
  for (std::size_t i = 1; i < poses.size(); ++i) {
    const double ci = std::cos(poses[i].yaw), si = std::sin(poses[i].yaw);
    const double dR11 = ci - c0, dR12 = -si - (-s0);
    const double dR21 = si - s0, dR22 = ci - c0;
    const double rhs1 = p0.p.x - poses[i].p.x;
    const double rhs2 = p0.p.y - poses[i].p.y;
    // normal equations A^T A t = A^T rhs for 2x2 rows
    A11 += dR11 * dR11 + dR21 * dR21;
    A12 += dR11 * dR12 + dR21 * dR22;
    A22 += dR12 * dR12 + dR22 * dR22;
    b1 += dR11 * rhs1 + dR21 * rhs2;
    b2 += dR12 * rhs1 + dR22 * rhs2;
  }
  const double det = A11 * A22 - A12 * A12;
  if (std::fabs(det) < 1e-12) return r;
  r.t.x = (A22 * b1 - A12 * b2) / det;
  r.t.y = (-A12 * b1 + A11 * b2) / det;
  math::Vec2 sum{0, 0};
  for (const auto& pose : poses) {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    sum.x += pose.p.x + c * r.t.x - s * r.t.y;
    sum.y += pose.p.y + s * r.t.x + c * r.t.y;
  }
  r.P.x = sum.x / static_cast<double>(poses.size());
  r.P.y = sum.y / static_cast<double>(poses.size());
  double sse = 0.0;
  for (const auto& pose : poses) {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const double px = pose.p.x + c * r.t.x - s * r.t.y;
    const double py = pose.p.y + s * r.t.x + c * r.t.y;
    sse += (px - r.P.x) * (px - r.P.x) + (py - r.P.y) * (py - r.P.y);
  }
  r.rms_mm = std::sqrt(sse / static_cast<double>(poses.size()));
  r.ok = r.rms_mm < 1.0;
  return r;
}

}  // namespace tool
}  // namespace prehend
