#pragma once
namespace prehend {
namespace estimator {
struct AlphaBeta {
  double alpha = 0.85;
  double beta = 0.005;
  double x = 0.0;
  double v = 0.0;
  void update(double z, double dt) {
    const double x_pred = x + v * dt;
    const double r = z - x_pred;
    x = x_pred + alpha * r;
    v = v + (beta / dt) * r;
  }
};
}  // namespace estimator
}  // namespace prehend
