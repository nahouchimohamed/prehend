#pragma once

#include "prehend/catalog/catalog.hpp"
#include "prehend/sim_hal/sim_hal.hpp"

#include <cmath>
#include <string>

namespace prehend {
namespace tool {

enum class GraspPhase { Approach, Descend, Engage, Verify, Lift, Done, Failed };

struct GraspResult {
  bool ok = false;
  int attempts = 0;
  std::string reason;
  double pick_x_mm = 0.0;
  double pick_y_mm = 0.0;
};

struct GraspSequencer {
  catalog::Item item;
  double approach_z_m = 0.15;
  double pick_z_m = 0.02;
  double engage_timeout_s = 0.4;
  double offset_mm = 2.0;  // shift the pick point along item yaw on retry
  double yaw_rad = 0.0;

  GraspResult run(sim_hal::SimHal& sim, double pick_x_mm, double pick_y_mm) {
    GraspResult r;
    r.pick_x_mm = pick_x_mm;
    r.pick_y_mm = pick_y_mm;
    const int max_a = item.max_attempts > 0 ? item.max_attempts : 1;
    for (int attempt = 1; attempt <= max_a; ++attempt) {
      r.attempts = attempt;
      const double ox = (attempt - 1) * offset_mm * std::cos(yaw_rad);
      const double oy = (attempt - 1) * offset_mm * std::sin(yaw_rad);
      r.pick_x_mm = pick_x_mm + ox;
      r.pick_y_mm = pick_y_mm + oy;
      // Approach / descend are kinematic placeholders in sim
      sim.z = approach_z_m;
      sim.z = pick_z_m;
      bool engaged = false;
      if (item.grip == catalog::Grip::Vacuum) {
        sim.write_digital({true, false});
        for (int k = 0; k < int(engage_timeout_s * 1000); ++k) {
          sim.step(0.001);
          if (sim.read_analog().vacuum_kpa <= item.vacuum_threshold_kpa) {
            engaged = true;
            break;
          }
        }
      } else {
        sim.closed_grip_mm = item.pinch_width_mm;
        sim.write_digital({false, true});
        for (int k = 0; k < int(engage_timeout_s * 1000); ++k) {
          sim.step(0.001);
          if (std::fabs(sim.read_analog().grip_width_mm - item.pinch_width_mm) <= 2.0) {
            engaged = true;
            break;
          }
        }
      }
      const bool present = sim.read_digital().part_present;
      if (engaged && present) {
        sim.z = approach_z_m;
        r.ok = true;
        return r;
      }
      // release and retry
      sim.write_digital({false, false});
      r.reason = engaged ? "part_absent" : "engage_failed";
    }
    r.ok = false;
    r.reason = "GraspFailed";
    return r;
  }
};

}  // namespace tool
}  // namespace prehend
