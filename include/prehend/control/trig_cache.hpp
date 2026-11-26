#pragma once
#include <cmath>
namespace prehend { namespace control {
struct TrigCache {
  double c1 = 1, s1 = 0, c12 = 1, s12 = 0;
  void update(double t1, double t2) {
    c1 = std::cos(t1); s1 = std::sin(t1);
    c12 = std::cos(t1 + t2); s12 = std::sin(t1 + t2);
  }
};
}} 
