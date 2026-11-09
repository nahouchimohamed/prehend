# Fieldbus register map

Modbus TCP holding registers (unit id 1):

| Addr | Meaning |
|------|---------|
| 0 | status (cell state enum) |
| 1 | alarm code |
| 2 | job id |
| 3 | items done |
| 4 | failures |
| 5-6 | last cycle ms (u32) |
| 10 | command: 1 start, 2 pause, 3 resume, 4 reset, 5 estop |

Function codes 3, 6, 16. On hosts where sockets are unreliable, the in-memory transport is used for tests; `prehend_cli serve-modbus` reports readiness.

# Commissioning

Teach named poses, jog in Manual with soft limits and singularity guard, persist home offsets as JSON.


