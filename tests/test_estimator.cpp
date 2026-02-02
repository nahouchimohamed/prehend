#include "doctest/doctest.h"
#include "prehend/estimator/alpha_beta.hpp"
#include <cmath>
#include <random>
using prehend::estimator::AlphaBeta;
TEST_CASE("alpha-beta beats finite differences on a noisy encoder") {
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 0.0005);
  const double dt = 0.001;
  const double scale = 2.0 * 3.14159265358979323846 / 4096.0;
  AlphaBeta ab;
  double true_q = 0.0, true_v = 0.4, prev_z = 0.0;
  double rms_ab = 0.0, rms_fd = 0.0;
  const int N = 2000;
  for (int k = 0; k < N; ++k) {
    true_q += true_v * dt;
    const double z = std::round(true_q / scale) * scale + noise(rng);
    ab.update(z, dt);
    const double fd = k == 0 ? 0.0 : (z - prev_z) / dt;
    prev_z = z;
    if (k > 200) {
      rms_ab += (ab.v - true_v) * (ab.v - true_v);
      rms_fd += (fd - true_v) * (fd - true_v);
    }
  }
  rms_ab = std::sqrt(rms_ab / (N - 200));
  rms_fd = std::sqrt(rms_fd / (N - 200));
  CHECK(rms_ab * 2.0 < rms_fd);  // at least 2x lower velocity RMS
}
