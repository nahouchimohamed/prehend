#pragma once

#include "prehend/config/validate.hpp"

#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace prehend {
namespace catalog {

enum class Grip { Vacuum, Pinch };

struct Item {
  std::string id;
  Grip grip = Grip::Vacuum;
  double mass_kg = 0.0;
  double height_mm = 0.0;
  double width_mm = 0.0;
  double vacuum_threshold_kpa = -40.0;
  double pinch_width_mm = 40.0;
  double speed_scale = 1.0;
  int max_attempts = 2;
  bool fragile = false;
};

inline std::vector<config::Field> item_fields(const std::string& base) {
  using config::FieldType;
  return {
      {base + "/id", FieldType::String, true},
      {base + "/grip", FieldType::String, true, 0, 0, false, {"vacuum", "pinch"}},
      {base + "/mass_kg", FieldType::Number, true, 0.0, 20.0, true},
      {base + "/height_mm", FieldType::Number, true, 1.0, 500.0, true},
      {base + "/width_mm", FieldType::Number, true, 1.0, 500.0, true},
      {base + "/vacuum_threshold_kpa", FieldType::Number, false},
      {base + "/pinch_width_mm", FieldType::Number, false},
      {base + "/speed_scale", FieldType::Number, false, 0.05, 1.0, true},
      {base + "/max_attempts", FieldType::Number, false, 1, 10, true},
      {base + "/fragile", FieldType::Bool, false},
  };
}

inline bool load(const nlohmann::json& root, std::unordered_map<std::string, Item>& out, std::vector<std::string>& errors) {
  out.clear();
  if (!root.is_array()) {
    errors.push_back("/: expected array of items");
    return false;
  }
  for (std::size_t i = 0; i < root.size(); ++i) {
    const std::string base = "/" + std::to_string(i);
    std::vector<config::Field> fields = item_fields(base);
    if (!config::validate(root, fields, errors)) return false;
    Item it;
    it.id = root[i].at("id").get<std::string>();
    const std::string g = root[i].at("grip").get<std::string>();
    if (g == "vacuum") it.grip = Grip::Vacuum;
    else if (g == "pinch") it.grip = Grip::Pinch;
    else {
      errors.push_back(base + "/grip: unexpected value");
      return false;
    }
    it.mass_kg = root[i].at("mass_kg").get<double>();
    it.height_mm = root[i].at("height_mm").get<double>();
    it.width_mm = root[i].at("width_mm").get<double>();
    if (root[i].contains("vacuum_threshold_kpa")) it.vacuum_threshold_kpa = root[i]["vacuum_threshold_kpa"].get<double>();
    if (root[i].contains("pinch_width_mm")) it.pinch_width_mm = root[i]["pinch_width_mm"].get<double>();
    if (root[i].contains("speed_scale")) it.speed_scale = root[i]["speed_scale"].get<double>();
    if (root[i].contains("max_attempts")) it.max_attempts = root[i]["max_attempts"].get<int>();
    if (root[i].contains("fragile")) it.fragile = root[i]["fragile"].get<bool>();
    out.emplace(it.id, it);
  }
  return true;
}

}  // namespace catalog
}  // namespace prehend
