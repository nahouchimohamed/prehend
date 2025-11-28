#include "doctest/doctest.h"

#include "prehend/version.hpp"

TEST_CASE("the library reports a version string") {
  CHECK(prehend::version() != nullptr);
  CHECK(prehend::version()[0] != '\0');
}
