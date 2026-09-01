# prehend

SCARA pick-and-place cell controller for item restocking. **Simulation only** — no hardware drivers, not safety-certified.

[![ci](https://github.com/nahouchimohamed/prehend/actions/workflows/ci.yml/badge.svg)](https://github.com/nahouchimohamed/prehend/actions/workflows/ci.yml)

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 8
ctest --test-dir build --output-on-failure
```

Optional sanitizers: `-DPREHEND_SANITIZE=ON`.

## CLI

```bash
./build/prehend_cli fk 0.2 0.5 0.1
./build/prehend_cli ik 0.4 0.2 0.1
./build/prehend_cli run --catalog config/catalog.json --job config/jobs/restock_demo.json --telemetry out.jsonl
```

## Docs

See docs/planning.md for planning, conveyor and visuals.

## License

MIT
