#include "doctest/doctest.h"
#include "prehend/config/validate.hpp"
using prehend::config::Field;
using prehend::config::FieldType;
using prehend::config::validate;

TEST_CASE("schema validation with json pointer errors") {
  nlohmann::json j = {{"detections", {{{"confidence", 1.5}}}}};
  std::vector<Field> fields = {
      {"/detections", FieldType::Array, true},
      {"/detections/0/confidence", FieldType::Number, true, 0.0, 1.0, true},
  };
  std::vector<std::string> errors;
  CHECK_FALSE(validate(j, fields, errors));
  REQUIRE_FALSE(errors.empty());
  CHECK(errors[0].find("/detections/0/confidence") != std::string::npos);
  CHECK(errors[0].find("[0,1]") != std::string::npos);
}
