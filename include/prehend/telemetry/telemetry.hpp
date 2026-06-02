#pragma once

#include "prehend/cell/job.hpp"

#include <nlohmann/json.hpp>
#include <ostream>
#include <string>

namespace prehend {
namespace telemetry {

inline void write_cycle(std::ostream& out, const cell::ItemResult& ir) {
  nlohmann::json j = {
      {"item", ir.item},
      {"slot", ir.slot},
      {"ok", ir.ok},
      {"needs_assist", ir.needs_assist},
      {"fault", ir.fault},
      {"cycle_s", ir.cycle_s},
  };
  out << j.dump() << "\n";
}

inline nlohmann::json summary_json(const cell::JobSummary& s) {
  return {
      {"picks", s.picks},
      {"failures", s.failures},
      {"mean_cycle_s", s.mean_cycle_s},
      {"picks_per_min", s.picks_per_min},
  };
}

}  // namespace telemetry
}  // namespace prehend
