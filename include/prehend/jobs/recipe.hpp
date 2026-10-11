#pragma once

#include "prehend/catalog/catalog.hpp"
#include "prehend/alarms/alarms.hpp"

#include <utility>

namespace prehend {
namespace jobs {

struct RecipeReload {
  std::unordered_map<std::string, catalog::Item> catalog;
  bool ok = false;
  std::vector<std::string> errors;
};

inline RecipeReload reload_recipe(const nlohmann::json& j,
                                  const std::unordered_map<std::string, catalog::Item>& previous,
                                  alarms::History& alarms) {
  RecipeReload r;
  if (!catalog::load(j, r.catalog, r.errors)) {
    r.catalog = previous;
    r.ok = false;
    alarms.push(alarms::by_code(1002));
    return r;
  }
  r.ok = true;
  return r;
}

}  // namespace jobs
}  // namespace prehend
