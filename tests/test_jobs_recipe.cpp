#include "doctest/doctest.h"
#include "prehend/jobs/recipe.hpp"
using prehend::alarms::History;
using prehend::jobs::reload_recipe;

TEST_CASE("recipe reload without stopping the cell") {
  History h;
  std::unordered_map<std::string, prehend::catalog::Item> prev;
  auto bad = nlohmann::json::parse(R"([{"id":"x","grip":"nope","mass_kg":1,"height_mm":1,"width_mm":1}])");
  auto r = reload_recipe(bad, prev, h);
  CHECK_FALSE(r.ok);
  CHECK(h.count == 1);
  auto good = nlohmann::json::parse(R"([{"id":"pet_500","grip":"vacuum","mass_kg":0.5,"height_mm":10,"width_mm":10}])");
  r = reload_recipe(good, prev, h);
  CHECK(r.ok);
  CHECK(r.catalog.count("pet_500") == 1);
}
