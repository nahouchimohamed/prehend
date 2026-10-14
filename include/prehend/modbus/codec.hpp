#pragma once

#include <cstdint>
#include <vector>

namespace prehend {
namespace modbus {

struct Mbap {
  std::uint16_t transaction = 0;
  std::uint16_t protocol = 0;
  std::uint16_t length = 0;
  std::uint8_t unit = 1;
};

inline void put_u16(std::vector<std::uint8_t>& out, std::uint16_t v) {
  out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xff));
  out.push_back(static_cast<std::uint8_t>(v & 0xff));
}

inline std::uint16_t get_u16(const std::uint8_t* p) {
  return static_cast<std::uint16_t>((p[0] << 8) | p[1]);
}

inline std::vector<std::uint8_t> exception_pdu(std::uint8_t fc, std::uint8_t code) {
  return {static_cast<std::uint8_t>(fc | 0x80), code};
}

inline std::vector<std::uint8_t> wrap_mbap(Mbap h, const std::vector<std::uint8_t>& pdu) {
  h.length = static_cast<std::uint16_t>(pdu.size() + 1);
  std::vector<std::uint8_t> out;
  put_u16(out, h.transaction);
  put_u16(out, h.protocol);
  put_u16(out, h.length);
  out.push_back(h.unit);
  out.insert(out.end(), pdu.begin(), pdu.end());
  return out;
}

inline std::vector<std::uint8_t> read_holding(const std::vector<std::uint16_t>& map, std::uint16_t addr,
                                              std::uint16_t qty) {
  if (qty == 0 || qty > 125) return exception_pdu(3, 3);
  if (static_cast<std::size_t>(addr) + qty > map.size()) return exception_pdu(3, 2);
  std::vector<std::uint8_t> pdu{3, static_cast<std::uint8_t>(qty * 2)};
  for (std::uint16_t i = 0; i < qty; ++i) put_u16(pdu, map[addr + i]);
  return pdu;
}

inline std::vector<std::uint8_t> write_single(std::vector<std::uint16_t>& map, std::uint16_t addr,
                                              std::uint16_t value) {
  if (addr >= map.size()) return exception_pdu(6, 2);
  map[addr] = value;
  std::vector<std::uint8_t> pdu{6};
  put_u16(pdu, addr);
  put_u16(pdu, value);
  return pdu;
}

inline std::vector<std::uint8_t> write_multiple(std::vector<std::uint16_t>& map, std::uint16_t addr,
                                                std::uint16_t qty, const std::uint16_t* values) {
  if (qty == 0 || qty > 123) return exception_pdu(16, 3);
  if (static_cast<std::size_t>(addr) + qty > map.size()) return exception_pdu(16, 2);
  for (std::uint16_t i = 0; i < qty; ++i) map[addr + i] = values[i];
  std::vector<std::uint8_t> pdu{16};
  put_u16(pdu, addr);
  put_u16(pdu, qty);
  return pdu;
}

}  // namespace modbus
}  // namespace prehend
