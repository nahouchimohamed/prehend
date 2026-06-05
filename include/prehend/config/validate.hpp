#pragma once

#include <nlohmann/json.hpp>
#include <sstream>
#include <string>
#include <vector>

namespace prehend {
namespace config {

enum class FieldType { Number, String, Bool, Array, Object };

struct Field {
  std::string path;
  FieldType type = FieldType::Number;
  bool required = true;
  double min = 0.0;
  double max = 0.0;
  bool has_range = false;
  std::vector<std::string> enums;

  static Field number(std::string path, bool required = true, bool ranged = false, double lo = 0, double hi = 0) {
    Field f;
    f.path = std::move(path);
    f.type = FieldType::Number;
    f.required = required;
    f.has_range = ranged;
    f.min = lo;
    f.max = hi;
    return f;
  }
  static Field string(std::string path, bool required = true, std::vector<std::string> enums = {}) {
    Field f;
    f.path = std::move(path);
    f.type = FieldType::String;
    f.required = required;
    f.enums = std::move(enums);
    return f;
  }
  static Field boolean(std::string path, bool required = false) {
    Field f;
    f.path = std::move(path);
    f.type = FieldType::Bool;
    f.required = required;
    return f;
  }
  static Field array(std::string path, bool required = true) {
    Field f;
    f.path = std::move(path);
    f.type = FieldType::Array;
    f.required = required;
    return f;
  }
};

inline const nlohmann::json* at_pointer(const nlohmann::json& root, const std::string& path, std::string& err) {
  try {
    return &root.at(nlohmann::json::json_pointer(path));
  } catch (...) {
    err = path + ": missing";
    return nullptr;
  }
}

inline bool validate(const nlohmann::json& root, const std::vector<Field>& fields, std::vector<std::string>& errors) {
  errors.clear();
  for (const Field& f : fields) {
    std::string miss;
    const nlohmann::json* node = at_pointer(root, f.path, miss);
    if (!node) {
      if (f.required) errors.push_back(miss);
      continue;
    }
    switch (f.type) {
      case FieldType::Number:
        if (!node->is_number()) {
          errors.push_back(f.path + ": expected number");
        } else if (f.has_range) {
          const double v = node->get<double>();
          if (v < f.min || v > f.max) {
            std::ostringstream os;
            os << f.path << ": expected number in [" << f.min << "," << f.max << "]";
            errors.push_back(os.str());
          }
        }
        break;
      case FieldType::String:
        if (!node->is_string()) {
          errors.push_back(f.path + ": expected string");
        } else if (!f.enums.empty()) {
          const std::string s = node->get<std::string>();
          bool ok = false;
          for (const auto& e : f.enums) if (e == s) ok = true;
          if (!ok) errors.push_back(f.path + ": unexpected value");
        }
        break;
      case FieldType::Bool:
        if (!node->is_boolean()) errors.push_back(f.path + ": expected bool");
        break;
      case FieldType::Array:
        if (!node->is_array()) errors.push_back(f.path + ": expected array");
        break;
      case FieldType::Object:
        if (!node->is_object()) errors.push_back(f.path + ": expected object");
        break;
    }
  }
  return errors.empty();
}

}  // namespace config
}  // namespace prehend
