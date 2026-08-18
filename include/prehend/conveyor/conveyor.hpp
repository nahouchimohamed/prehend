#pragma once

namespace prehend {
namespace conveyor {

struct Belt {
  double vb = 0.1;  // m/s along +x
  double x = 0.0;
  double encoder_m = 0.0;
  void step(double dt) {
    x += vb * dt;
    encoder_m += vb * dt;
  }
};

struct MovingItem {
  double x_c = 0.0;
  double y = 0.0;
  double z = 0.05;
  double t_d = 0.0;
  double pose_x(double t, double vb) const { return x_c + vb * (t - t_d); }
};

inline double intercept_time(const MovingItem& item, double now, double vb, double x_min, double x_max,
                             double (*move_time)(double x, double y, double z), int iters = 10) {
  double t_p = now + 0.5;
  for (int i = 0; i < iters; ++i) {
    const double x = item.pose_x(t_p, vb);
    if (x < x_min || x > x_max) return -1.0;
    t_p = now + move_time(x, item.y, item.z);
  }
  const double x = item.pose_x(t_p, vb);
  if (x < x_min || x > x_max) return -1.0;
  return t_p;
}

}  // namespace conveyor
}  // namespace prehend
