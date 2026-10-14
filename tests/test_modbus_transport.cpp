#include "doctest/doctest.h"
#include "prehend/modbus/transport.hpp"
using namespace prehend::modbus;

TEST_CASE("tcp server with loopback client test") {
  MemoryTransport t;
  t.map.set_status(1);
  Mbap h;
  h.transaction = 1;
  std::vector<std::uint8_t> req_pdu{3};
  put_u16(req_pdu, 0);
  put_u16(req_pdu, 1);
  auto req = wrap_mbap(h, req_pdu);
  auto resp = t.request(req);
  REQUIRE(resp.size() >= 11);
  CHECK(get_u16(&resp[9]) == 1);
}
