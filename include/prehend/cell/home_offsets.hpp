#pragma once

#include <nlohmann/json.hpp>

namespace prehend {
namespace cell {

struct HomeOffsets {  // persist to JSON file
  double t1 = 0, t2 = 0, z = 0, t4 = 0;

  nlohmann::json to_json() const { return {{"t1", t1}, {"t2", t2}, {"z", z}, {"t4", t4}}; }

  static HomeOffsets from_json(const nlohmann::json& j) {
    HomeOffsets o;
    o.t1 = j.value("t1", 0.0);
    o.t2 = j.value("t2", 0.0);
    o.z = j.value("z", 0.0);
    o.t4 = j.value("t4", 0.0);
    return o;
  }
};

}  // namespace cell
}  // namespace prehend
