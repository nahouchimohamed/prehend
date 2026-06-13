# Kinematics

SCARA planar arm with vertical axis and wrist yaw.

```
x = l1*cos(t1) + l2*cos(t1+t2)
y = l1*sin(t1) + l2*sin(t1+t2)
z = z
yaw = wrap(t1 + t2 + t4)
```

Inverse kinematics uses the law of cosines with elbow selection. Round-trip error must stay below 1e-9 m inside joint limits.

# Cell states

```mermaid
stateDiagram-v2
  [*] --> Boot
  Boot --> Homing
  Homing --> Ready
  Ready --> Running
  Running --> Paused
  Paused --> Running
  Ready --> Manual
  Manual --> Ready
  Running --> Fault
  Paused --> Fault
  Ready --> Fault
  Running --> EStop
  Fault --> Homing: reset
  EStop --> Homing: reset
```

Simulation only. Not safety-certified. No hardware drivers.
