#pragma once

#include "prehend/alarms/alarms.hpp"
#include "prehend/cell/cycle.hpp"
#include "prehend/cell/fsm.hpp"
#include "prehend/cell/shelf.hpp"
#include "prehend/vision/vision.hpp"

#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace prehend {
namespace cell {

struct ItemResult {
  std::string item;
  int slot = -1;
  bool ok = false;
  bool needs_assist = false;
  std::string fault;
  double cycle_s = 0.0;
};

struct JobSummary {
  int picks = 0;
  int failures = 0;
  double mean_cycle_s = 0.0;
  double picks_per_min = 0.0;
  std::vector<ItemResult> items;
};

struct RecoveryPolicy {
  std::unordered_map<int, std::string> by_code;  // skip_item | abort_job | retry:N
  std::string get(int code) const {
    auto it = by_code.find(code);
    if (it != by_code.end()) return it->second;
    return "abort_job";
  }
};

inline JobSummary run_job(sim_hal::SimHal& sim, CellFsm& fsm,
                          const std::unordered_map<std::string, catalog::Item>& catalog,
                          const Shelf& shelf, const std::vector<vision::Detection>& detections,
                          const RecoveryPolicy& policy, bool* pause_flag = nullptr) {
  JobSummary sum;
  if (fsm.state != State::Running) fsm.request(State::Running);
  int next_slot = 0;
  double total_cycle = 0.0;
  for (const auto& det : detections) {
    if (pause_flag && *pause_flag) {
      fsm.on_light_curtain(false);
      while (pause_flag && *pause_flag) {
        // frozen
        break;
      }
      if (fsm.state == State::Paused) {
        fsm.on_light_curtain(true);
        fsm.request(State::Running);
      }
    }
    auto it = catalog.find(det.item);
    if (it == catalog.end()) {
      ItemResult ir;
      ir.item = det.item;
      ir.fault = "unknown_item";
      ir.needs_assist = true;
      sum.items.push_back(ir);
      ++sum.failures;
      continue;
    }
    if (next_slot >= shelf.slot_count()) break;
    auto xy = shelf.slot_xy(next_slot);
    PoseMm pick{det.x_mm, det.y_mm, 20.0, det.yaw_deg};
    PoseMm place{xy.first, xy.second, shelf.origin_z_mm, 0.0};
    auto cr = pick_and_place(sim, it->second, pick, place);
    ItemResult ir;
    ir.item = det.item;
    ir.slot = next_slot;
    ir.ok = cr.ok;
    ir.needs_assist = cr.needs_assist;
    ir.fault = cr.fault;
    ir.cycle_s = cr.cycle_s;
    total_cycle += cr.cycle_s;
    if (cr.ok) {
      ++sum.picks;
      ++next_slot;
    } else {
      ++sum.failures;
      const int code = cr.fault == "GraspFailed" ? 2001 : 1003;
      fsm.alarms.push(alarms::by_code(code));
      const std::string action = policy.get(code);
      if (action == "skip_item") {
        ++next_slot;  // still consume slot? plan: item skipped, needs_assist
      } else if (action.rfind("retry:", 0) == 0) {
        // already retried inside grasp; treat as skip
        ++next_slot;
      } else {
        sum.items.push_back(ir);
        break;
      }
    }
    sum.items.push_back(ir);
  }
  const int n = sum.picks + sum.failures;
  sum.mean_cycle_s = n ? total_cycle / n : 0.0;
  sum.picks_per_min = total_cycle > 0 ? sum.picks * 60.0 / total_cycle : 0.0;
  if (fsm.state == State::Running) fsm.request(State::Ready);
  return sum;
}

}  // namespace cell
}  // namespace prehend
