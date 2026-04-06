#pragma once

#include "prehend/math/math.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace prehend {
namespace vision {

struct Detection {
  std::string item;
  double x_mm = 0.0;
  double y_mm = 0.0;
  double yaw_deg = 0.0;
  double confidence = 0.0;
};

inline std::vector<Detection> filter_detections(const std::vector<Detection>& in, double min_conf,
                                                double dup_mm = 15.0) {
  std::vector<Detection> out;
  for (const auto& d : in) {
    if (d.confidence < min_conf) continue;
    bool replaced = false;
    for (auto& o : out) {
      if (o.item == d.item && std::hypot(o.x_mm - d.x_mm, o.y_mm - d.y_mm) < dup_mm) {
        if (d.confidence > o.confidence) o = d;
        replaced = true;
        break;
      }
    }
    if (!replaced) out.push_back(d);
  }
  return out;
}

struct Rigid2 {
  double theta = 0.0;
  double tx = 0.0;
  double ty = 0.0;
  double rms_mm = 0.0;
  bool ok = false;
};

inline Rigid2 calibrate_camera_robot(const std::vector<math::Vec2>& cam,
                                     const std::vector<math::Vec2>& robot,
                                     double max_rms_mm = 2.0) {
  Rigid2 r;
  if (cam.size() < 3 || cam.size() != robot.size()) return r;
  math::Vec2 c_cam{0, 0}, c_rob{0, 0};
  for (std::size_t i = 0; i < cam.size(); ++i) {
    c_cam.x += cam[i].x;
    c_cam.y += cam[i].y;
    c_rob.x += robot[i].x;
    c_rob.y += robot[i].y;
  }
  const double n = static_cast<double>(cam.size());
  c_cam.x /= n;
  c_cam.y /= n;
  c_rob.x /= n;
  c_rob.y /= n;
  double sum_dot = 0.0, sum_cross = 0.0;
  for (std::size_t i = 0; i < cam.size(); ++i) {
    const double cx = cam[i].x - c_cam.x;
    const double cy = cam[i].y - c_cam.y;
    const double rx = robot[i].x - c_rob.x;
    const double ry = robot[i].y - c_rob.y;
    sum_dot += cx * rx + cy * ry;
    sum_cross += cx * ry - cy * rx;
  }
  r.theta = std::atan2(sum_cross, sum_dot);
  const double ct = std::cos(r.theta), st = std::sin(r.theta);
  r.tx = c_rob.x - (ct * c_cam.x - st * c_cam.y);
  r.ty = c_rob.y - (st * c_cam.x + ct * c_cam.y);
  double sse = 0.0;
  for (std::size_t i = 0; i < cam.size(); ++i) {
    const double px = ct * cam[i].x - st * cam[i].y + r.tx;
    const double py = st * cam[i].x + ct * cam[i].y + r.ty;
    sse += (px - robot[i].x) * (px - robot[i].x) + (py - robot[i].y) * (py - robot[i].y);
  }
  r.rms_mm = std::sqrt(sse / n);
  r.ok = r.rms_mm <= max_rms_mm;
  return r;
}

}  // namespace vision
}  // namespace prehend
