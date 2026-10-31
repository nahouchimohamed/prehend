#include "prehend/control/pid.hpp"
#include "prehend/kinematics/scara.hpp"
#include "prehend/trajectory/trapezoid.hpp"

#include <chrono>
#include <iostream>

int main() {
  using clock = std::chrono::steady_clock;
  const int N = 200000;

  auto t0 = clock::now();
  prehend::kinematics::Pose p{0.4, 0.15, 0.1, 0.0};
  for (int i = 0; i < N; ++i) {
    p.x = 0.35 + 0.000001 * (i % 100);
    (void)prehend::kinematics::ik(p, prehend::kinematics::Elbow::Left);
  }
  auto t1 = clock::now();
  const double ik_ops = N / std::chrono::duration<double>(t1 - t0).count();

  auto trap = prehend::trajectory::Trapezoid::make(0.5, 0.4, 1.5);
  t0 = clock::now();
  double acc = 0.0;
  for (int i = 0; i < N; ++i) acc += trap.s((i % 1000) * 0.001);
  t1 = clock::now();
  const double samp_ops = N / std::chrono::duration<double>(t1 - t0).count();
  (void)acc;

  prehend::control::Pid pid(prehend::control::PidGains{40, 2, 3, 10, 0.2});
  t0 = clock::now();
  double u = 0.0;
  for (int i = 0; i < N; ++i) u += pid.step(0.5, 0.49, 0.001);
  t1 = clock::now();
  const double servo_ops = N / std::chrono::duration<double>(t1 - t0).count();
  (void)u;

  std::cout << "ik_ops_per_s " << ik_ops << "\n";
  std::cout << "sample_ops_per_s " << samp_ops << "\n";
  std::cout << "servo_ops_per_s " << servo_ops << "\n";
  return 0;
}
