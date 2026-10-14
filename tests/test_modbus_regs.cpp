#include "doctest/doctest.h"
#include "prehend/modbus/registers.hpp"
using prehend::modbus::RegisterMap;

TEST_CASE("register map for status, commands and alarms") {
  RegisterMap m;
  m.set_status(3);
  m.set_alarm(2001);
  m.set_cycle_ms(1500);
  m.regs[10] = 1;
  CHECK(m.command() == 1);
  CHECK(m.regs[5] == 0);
  CHECK(m.regs[6] == 1500);
}
