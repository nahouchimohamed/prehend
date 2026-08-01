#include "doctest/doctest.h"
#include "prehend/conveyor/conveyor.hpp"
using prehend::conveyor::Belt;

TEST_CASE("encoder-based belt model in the simulator") {
  Belt b;
  b.vb = 0.2;
  for (int i = 0; i < 1000; ++i) b.step(0.001);
  CHECK(b.encoder_m == doctest::Approx(0.2));
}
