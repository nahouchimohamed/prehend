#pragma once

#include "prehend/alarms/alarms.hpp"
#include "prehend/math/math.hpp"

#include <string>

namespace prehend {
namespace cell {

enum class State { Boot, Homing, Ready, Running, Paused, Fault, EStop, Manual };

inline const char* state_name(State s) {
  switch (s) {
    case State::Boot: return "Boot";
    case State::Homing: return "Homing";
    case State::Ready: return "Ready";
    case State::Running: return "Running";
    case State::Paused: return "Paused";
    case State::Fault: return "Fault";
    case State::EStop: return "EStop";
    case State::Manual: return "Manual";
  }
  return "?";
}

struct TransitionResult {
  bool ok = false;
  std::string error;
};

struct CellFsm {
  State state = State::Boot;
  bool estop_latched = false;
  bool curtain_clear = true;
  double speed_override = 1.0;
  alarms::History alarms;

  TransitionResult request(State next) {
    if (next == state) return {true, {}};
    auto fail = [&](const char* msg) { return TransitionResult{false, msg}; };

    if (next == State::EStop) {
      state = State::EStop;
      estop_latched = true;
      alarms.push(alarms::by_code(3002));
      return {true, {}};
    }
    if (next == State::Fault) {
      if (state == State::EStop) return fail("cannot fault while estop");
      state = State::Fault;
      return {true, {}};
    }

    switch (state) {
      case State::Boot:
        if (next == State::Homing) { state = next; return {true, {}}; }
        break;
      case State::Homing:
        if (next == State::Ready) { state = next; return {true, {}}; }
        break;
      case State::Ready:
        if (next == State::Running || next == State::Homing || next == State::Manual) {
          state = next;
          return {true, {}};
        }
        break;
      case State::Running:
        if (next == State::Paused || next == State::Ready) { state = next; return {true, {}}; }
        break;
      case State::Paused:
        if (next == State::Running) {
          if (!curtain_clear) return fail("curtain not clear");
          state = next;
          return {true, {}};
        }
        if (next == State::Ready) { state = next; return {true, {}}; }
        break;
      case State::Fault:
      case State::EStop:
        // leave only through reset -> Homing
        if (next == State::Homing) {
          if (state == State::EStop && estop_latched) {
            // reset clears latch
            estop_latched = false;
          }
          state = State::Homing;
          return {true, {}};
        }
        break;
      case State::Manual:
        if (next == State::Ready || next == State::Homing) { state = next; return {true, {}}; }
        break;
    }
    return fail("illegal transition");
  }

  TransitionResult reset() { return request(State::Homing); }

  void on_light_curtain(bool clear) {
    curtain_clear = clear;
    if (!clear && state == State::Running) {
      request(State::Paused);
      alarms.push(alarms::by_code(3001));
    }
  }

  void set_speed_override(double s) {
    speed_override = math::clamp(s, 0.05, 1.0);
  }
};

}  // namespace cell
}  // namespace prehend
