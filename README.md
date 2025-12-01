# Prehend

[![ci](https://github.com/nahouchimohamed/prehend/actions/workflows/ci.yml/badge.svg)](https://github.com/nahouchimohamed/prehend/actions/workflows/ci.yml)

SCARA pick-and-place cell controller for item restocking.

Simulation only: no hardware drivers, not safety-certified. The library plans
kinematics and motion, runs a simulated cell through restock jobs, and records
cycle telemetry.

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

On Windows with MinGW:

```bash
cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```
