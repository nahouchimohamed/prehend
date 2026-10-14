#pragma once

#include "prehend/modbus/codec.hpp"

namespace prehend {
namespace modbus {

struct RegisterMap {
  std::vector<std::uint16_t> regs;
  RegisterMap() : regs(32, 0) {}
  void set_status(std::uint16_t s) { regs[0] = s; }
  void set_alarm(std::uint16_t a) { regs[1] = a; }
  void set_job_id(std::uint16_t id) { regs[2] = id; }
  void set_items_done(std::uint16_t n) { regs[3] = n; }
  void set_failures(std::uint16_t n) { regs[4] = n; }
  void set_cycle_ms(std::uint32_t ms) {
    regs[5] = static_cast<std::uint16_t>((ms >> 16) & 0xffff);
    regs[6] = static_cast<std::uint16_t>(ms & 0xffff);
  }
  std::uint16_t command() const { return regs[10]; }
  void clear_command() { regs[10] = 0; }
};

}  // namespace modbus
}  // namespace prehend
