#include "doctest/doctest.h"
#include "prehend/vision/vision.hpp"
using prehend::vision::Detection;
using prehend::vision::filter_detections;

TEST_CASE("detection parsing, confidence filter and duplicate suppression") {
  std::vector<Detection> in = {
      {"pet_500", 10, 20, 0, 0.3},
      {"pet_500", 12, 21, 0, 0.9},
      {"onigiri", 100, 50, 10, 0.8},
  };
  auto out = filter_detections(in, 0.5);
  CHECK(out.size() == 2);
  CHECK(out[0].confidence == doctest::Approx(0.9));
}
