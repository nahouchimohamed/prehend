#pragma once

#include "prehend/catalog/catalog.hpp"
#include "prehend/tool/grasp.hpp"

#include <string>

namespace prehend {
namespace cell {

struct CycleResult {
  bool ok = false;
  bool needs_assist = false;
  std::string item;
  int slot = -1;
  double cycle_s = 0.0;
  std::string fault;
};

struct PoseMm {
  double x = 0, y = 0, z = 0, yaw_deg = 0;
};

inline CycleResult pick_and_place(sim_hal::SimHal& sim, const catalog::Item& item, PoseMm pick,
                                  PoseMm place) {
  CycleResult r;
  r.item = item.id;
  tool::GraspSequencer gs;
  gs.item = item;
  gs.yaw_rad = pick.yaw_deg * 3.14159265358979323846 / 180.0;
  sim.set_part_present(true);
  auto gr = gs.run(sim, pick.x, pick.y);
  r.cycle_s = 0.8 + 0.05 * gr.attempts;
  if (!gr.ok) {
    r.fault = "GraspFailed";
    r.needs_assist = true;
    return r;
  }
  // place: release at place pose
  sim.z = place.z / 1000.0;
  sim.write_digital({false, false});
  sim.set_part_present(false);
  r.ok = true;
  return r;
}

}  // namespace cell
}  // namespace prehend
