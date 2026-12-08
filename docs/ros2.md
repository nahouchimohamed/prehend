# ROS 2 wrapper

Optional package `ros2/prehend_ros2` wraps the Prehend simulation for integration testing. The core CMake library does not depend on ROS 2.

## Nodes

| Node | Role |
|------|------|
| `scara_node` | Publishes `joint_states` and `tcp_pose` at 50 Hz; services `fk` / `ik`; subscribes to `joint_command` |
| `cell_node` | Publishes `cell_state`; services `reset`, `start`, `pause`, `resume`, `estop` |

## Build (ROS 2 Humble)

```bash
# from a sourced ROS 2 environment
cd ros2
colcon build --packages-select prehend_ros2
source install/setup.bash
ros2 launch prehend_ros2 sim.launch.py
```

FK / IK smoke:

```bash
ros2 service call /fk prehend_ros2/srv/Fk "{t1: 0.2, t2: 0.5, z: 0.1, t4: 0.0}"
ros2 service call /ik prehend_ros2/srv/Ik "{x: 0.4, y: 0.2, z: 0.1, yaw: 0.0, elbow: left}"
```

Simulation only — no hardware drivers, not safety-certified.
