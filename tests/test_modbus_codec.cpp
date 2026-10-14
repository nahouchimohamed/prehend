#include "doctest/doctest.h"
#include "prehend/modbus/codec.hpp"
using namespace prehend::modbus;

TEST_CASE("mbap framing with function codes 3, 6 and 16") {
  std::vector<std::uint16_t> map(32, 0);
  map[0] = 0x1234;
  auto pdu = read_holding(map, 0, 1);
  CHECK(pdu[0] == 3);
  CHECK(get_u16(&pdu[2]) == 0x1234);
  auto w = write_single(map, 10, 42);
  CHECK(map[10] == 42);
  std::uint16_t vals[2] = {7, 8};
  write_multiple(map, 11, 2, vals);
  CHECK(map[11] == 7);
  Mbap h;
  h.transaction = 9;
  auto frame = wrap_mbap(h, pdu);
  CHECK(frame.size() == 7 + pdu.size());
}
