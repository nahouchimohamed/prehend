#pragma once

#include "prehend/cell/job.hpp"
#include "prehend/conveyor/follow.hpp"

namespace prehend {
namespace cell {

struct ConveyorJobResult {
  int tracked_picks = 0;
  int misses = 0;
};

inline ConveyorJobResult run_conveyor_picks(sim_hal::SimHal& sim,
                                            const catalog::Item& item, double vb, int n) {
  ConveyorJobResult r;
  conveyor::Belt belt;
  belt.vb = vb;
  for (int i = 0; i < n; ++i) {
    conveyor::MovingItem mi;
    mi.x_c = 0.25;
    mi.y = 0.12;
    mi.z = 0.04;
    mi.t_d = 0.0;
    conveyor::FollowTarget ft;
    ft.item = mi;
    ft.vb = vb;
    bool ok = true;
    for (double t = 0; t < 0.5; t += 0.01) {
      belt.step(0.01);
      if (!ft.sample(t)) { ok = false; break; }
    }
    sim.set_part_present(true);
    tool::GraspSequencer gs;
    gs.item = item;
    auto gr = gs.run(sim, mi.pose_x(0.3, vb) * 1000.0, mi.y * 1000.0);
    if (ok && gr.ok) ++r.tracked_picks;
    else ++r.misses;
  }
  return r;
}

}  // namespace cell
}  // namespace prehend
