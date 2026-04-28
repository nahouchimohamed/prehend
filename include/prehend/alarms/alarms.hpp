#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace prehend {
namespace alarms {

enum class Severity { Warning, Fault, Estop };

struct Alarm {
  int code = 0;
  std::string name;
  Severity severity = Severity::Fault;
};

inline Alarm by_code(int code) {
  switch (code) {
    case 1001: return {1001, "JointLimit", Severity::Fault};
    case 1002: return {1002, "FollowingError", Severity::Fault};
    case 1003: return {1003, "IKUnreachable", Severity::Fault};
    case 2001: return {2001, "GraspFailed", Severity::Warning};
    case 2002: return {2002, "VacuumLoss", Severity::Fault};
    case 3001: return {3001, "LightCurtain", Severity::Warning};
    case 3002: return {3002, "EStop", Severity::Estop};
    case 4001: return {4001, "Collision", Severity::Fault};
    default: return {code, "Unknown", Severity::Fault};
  }
}

struct History {
  static constexpr std::size_t N = 256;
  std::array<Alarm, N> buf{};
  std::size_t head = 0;
  std::size_t count = 0;
  void push(Alarm a) {
    buf[head] = a;
    head = (head + 1) % N;
    if (count < N) ++count;
  }
  Alarm latest() const {
    if (count == 0) return {};
    return buf[(head + N - 1) % N];
  }
};

}  // namespace alarms
}  // namespace prehend
