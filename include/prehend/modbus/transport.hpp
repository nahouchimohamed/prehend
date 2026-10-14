#pragma once

#include "prehend/modbus/registers.hpp"

namespace prehend {
namespace modbus {

struct MemoryTransport {
  RegisterMap map;
  std::vector<std::uint8_t> request(const std::vector<std::uint8_t>& frame) {
    if (frame.size() < 8) return {};
    Mbap h;
    h.transaction = get_u16(&frame[0]);
    h.unit = frame[6];
    const std::uint8_t fc = frame[7];
    std::vector<std::uint8_t> pdu;
    if (fc == 3) {
      pdu = read_holding(map.regs, get_u16(&frame[8]), get_u16(&frame[10]));
    } else if (fc == 6) {
      pdu = write_single(map.regs, get_u16(&frame[8]), get_u16(&frame[10]));
    } else {
      pdu = exception_pdu(fc, 1);
    }
    return wrap_mbap(h, pdu);
  }
};

}  // namespace modbus
}  // namespace prehend
