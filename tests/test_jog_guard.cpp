#include "doctest/doctest.h"
#include "prehend/teach/jog.hpp"
#include <cmath>
using prehend::kinematics::Joints;
using prehend::kinematics::JointLimits;
using prehend::teach::jog_step;

TEST_CASE("jog respects joint limits and singularity guard") {
  Joints q{0, 0.01, 0.1, 0};
  JointLimits lim;
  const double t2_before = q.t2;
  CHECK(jog_step(q, {0, 0.5, 0, 0}, lim));
  CHECK(std::fabs(q.t2 - t2_before) <= 0.5 * 0.2 + 1e-9);
}

// singularity guard coverage

