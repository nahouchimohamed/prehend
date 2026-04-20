#include "doctest/doctest.h"
#include "prehend/catalog/catalog.hpp"
using prehend::catalog::load;

TEST_CASE("item profiles loaded from json") {
  const char* raw = R"([
    {"id":"pet_500","grip":"vacuum","mass_kg":0.52,"height_mm":210,"width_mm":65,"vacuum_threshold_kpa":-55,"speed_scale":1.0,"max_attempts":3,"fragile":false},
    {"id":"can_coffee_185","grip":"pinch","mass_kg":0.21,"height_mm":55,"width_mm":53,"pinch_width_mm":53,"speed_scale":1.0,"max_attempts":2,"fragile":false},
    {"id":"onigiri","grip":"vacuum","mass_kg":0.12,"height_mm":50,"width_mm":70,"vacuum_threshold_kpa":-45,"speed_scale":0.8,"max_attempts":2,"fragile":true},
    {"id":"sandwich","grip":"pinch","mass_kg":0.18,"height_mm":40,"width_mm":120,"pinch_width_mm":120,"speed_scale":0.7,"max_attempts":2,"fragile":true},
    {"id":"bento_standard","grip":"pinch","mass_kg":0.45,"height_mm":55,"width_mm":180,"pinch_width_mm":180,"speed_scale":0.6,"max_attempts":2,"fragile":false}
  ])";
  auto j = nlohmann::json::parse(raw);
  std::unordered_map<std::string, prehend::catalog::Item> items;
  std::vector<std::string> errors;
  REQUIRE(load(j, items, errors));
  CHECK(items.count("pet_500") == 1);
  CHECK(items.count("bento_standard") == 1);
}
