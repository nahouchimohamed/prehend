#include "doctest/doctest.h"
#include "prehend/modbus/transport.hpp"
using namespace prehend::modbus;

TEST_CASE("a client starts a job and reads cycle results") {
  MemoryTransport t;
  Mbap h;
  h.transaction = 2;
  std::vector<std::uint8_t> w{6};
  put_u16(w, 10);
  put_u16(w, 1);
  t.request(wrap_mbap(h, w));
  CHECK(t.map.command() == 1);
  t.map.set_items_done(3);
  t.map.set_cycle_ms(900);
  t.map.clear_command();
  std::vector<std::uint8_t> r{3};
  put_u16(r, 3);
  put_u16(r, 1);
  auto resp = t.request(wrap_mbap(h, r));
  CHECK(get_u16(&resp[9]) == 3);
}
