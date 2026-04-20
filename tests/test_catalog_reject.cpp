#include "doctest/doctest.h"
#include "prehend/catalog/catalog.hpp"
using prehend::catalog::load;

TEST_CASE("missing fields and unknown grip types are rejected") {
  auto j = nlohmann::json::parse(R"([{"id":"x","grip":"suction","mass_kg":1,"height_mm":10,"width_mm":10}])");
  std::unordered_map<std::string, prehend::catalog::Item> items;
  std::vector<std::string> errors;
  CHECK_FALSE(load(j, items, errors));
  REQUIRE_FALSE(errors.empty());

  auto j2 = nlohmann::json::parse(R"([{"id":"x","grip":"vacuum"}])");
  errors.clear();
  CHECK_FALSE(load(j2, items, errors));
}
