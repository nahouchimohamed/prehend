#pragma once

#include "prehend/kinematics/scara.hpp"

#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>

namespace prehend {
namespace teach {

struct TeachStore {
  std::unordered_map<std::string, kinematics::Joints> points;

  void set(const std::string& name, const kinematics::Joints& q) { points[name] = q; }

  bool get(const std::string& name, kinematics::Joints& q) const {
    auto it = points.find(name);
    if (it == points.end()) return false;
    q = it->second;
    return true;
  }

  nlohmann::json to_json() const {
    nlohmann::json j = nlohmann::json::object();
    for (auto& kv : points) {
      j[kv.first] = nlohmann::json::array({kv.second.t1, kv.second.t2, kv.second.z, kv.second.t4});
    }
    return j;
  }

  static TeachStore from_json(const nlohmann::json& j) {
    TeachStore s;
    for (auto it = j.begin(); it != j.end(); ++it) {
      kinematics::Joints q;
      q.t1 = it.value()[0];
      q.t2 = it.value()[1];
      q.z = it.value()[2];
      q.t4 = it.value()[3];
      s.points[it.key()] = q;
    }
    return s;
  }
};

}  // namespace teach
}  // namespace prehend
