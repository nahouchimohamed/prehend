#include "prehend/version.hpp"

// Keeps the translation unit for the library while headers stay header-only where possible.
namespace prehend {
namespace {
const char* const kVersion = version();
}
}  // namespace prehend
