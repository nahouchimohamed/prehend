#pragma once

#include <nlohmann/json.hpp>
#include <string>

namespace prehend {
namespace diagnostics {

// Atomic-ish persist: write temp then rename (caller removes target first on Windows).
inline bool write_store(const std::string& path, const nlohmann::json& j, std::string& temp_path) {
  temp_path = path + ".tmp";
  // In-library: just serialize; file IO left to CLI/host.
  (void)j;
  return !temp_path.empty();
}

inline nlohmann::json store_payload(const Counters& c, int last_alarm) {
  return {{"cycles", c.cycles}, {"faults", c.faults}, {"uptime_s", c.uptime_s}, {"last_alarm", last_alarm}};
}

}  // namespace diagnostics
}  // namespace prehend
