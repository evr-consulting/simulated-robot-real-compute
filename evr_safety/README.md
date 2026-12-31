# evr_safety

Application-level safety gate (v1): `cmd_vel_raw` → **safety_gate** → `cmd_vel`. A C++ node (rclcpp); the launch file is Python, as is usual in ROS 2.
Read [SAFETY.md](SAFETY.md) first: scope, assumptions, requirements, limits.

## Usage

```bash
cd ~/ws && colcon build --packages-select evr_safety && source install/setup.bash

# Terminal 1: the gate
ros2 launch evr_safety safety_gate.launch.py

# Terminal 2: the teleop publishes to the gate (not to the robot)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw

# Terminal 3: release (at startup and after every fault), with a zero command
ros2 service call /safety/acknowledge std_srvs/srv/Trigger

# Watch
ros2 topic echo /safety/status
```

The gate needs the lidar point cloud (`/point_cloud`), the odometry (`/odom`) and the TF (`odom → base_link`) to be arriving.

Simulation only: to avoid typing the acknowledgement at each restart, `bash ../gate_nova_carter.sh auto` makes the gate release itself after 3 s of healthy inputs (off by default; it still refuses while an input is stale or a non-zero command flows; see [SAFETY.md](SAFETY.md) §5b). Never on a physical robot.

Configuration: `config/safety_gate.yaml` (topics, timeouts in real seconds, speed ceilings).

## Tests

```bash
cd ~/ws && colcon build --packages-select evr_safety && colcon test --packages-select evr_safety && colcon test-result --verbose
```

25 unit tests on the decision logic (GoogleTest, no ROS running; colcon's summary says 27 because it also counts the two test executables). To exercise the running node with a stand-in robot (point cloud, odometry, TF and command that it cuts one at a time), with `~/ws` sourced:

```bash
python3 evr_safety/test/integration_scenarios.py
```

What was verified, where, and what was not: [SAFETY.md](SAFETY.md) §4 and §6.

## Log

One CSV per launch in `~/evr_runs/safety/` (one line at every state change).

License: Apache-2.0.
