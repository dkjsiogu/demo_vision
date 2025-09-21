# ballistic_aim

Minimal ROS2 C++ package that subscribes `Target` messages and publishes `Aim` messages (yaw, pitch) computed by a simple ballistic solver.

Files:
- `msg/Target.msg` -- incoming target data
- `msg/Aim.msg` -- published aim (yaw, pitch)
- `src/ballistic_solver.cpp` -- C++ node (C++17)
- `launch/ballistic_launch.py` -- simple launch file

Build

Place this package into a ROS2 workspace `src/` and run:

```bash
colcon build --packages-select ballistic_aim
```

Run

Source the install and launch:

```bash
source install/setup.bash
ros2 launch ballistic_aim ballistic_launch.py
```

Notes

- The solver uses an assumed muzzle velocity and a simple bisection solve for pitch. Tweak `v0` in `src/ballistic_solver.cpp` or parameterize as needed.
