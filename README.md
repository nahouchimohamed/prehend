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

See `docs/planning.md` for planning, conveyor and visuals. See `docs/ros2.md` for the optional ROS 2 wrapper.

## ROS 2 (optional)

The core library does not require ROS 2. An ament package lives under `ros2/prehend_ros2` (Humble):

```bash
cd ros2
colcon build --packages-select prehend_ros2
source install/setup.bash
ros2 launch prehend_ros2 sim.launch.py
```

## License

MIT
