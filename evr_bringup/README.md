# evr_bringup: lidar-only mapping with RTAB-Map on a Jetson

Runs lidar-only RTAB-Map on a Jetson, logs the Jetson's load, and saves the map when you stop it.
The simulator (Isaac Sim) runs on a workstation on the same network; the Jetson sends the velocity commands.

Reference platform: reComputer Orin NX 8 GB, JetPack 7.2 (Ubuntu 24.04), ROS 2 Jazzy.
Nothing in the build is specific to the Jetson (tested only on it): only the load logger uses `tegrastats` (shipped with JetPack).
On another machine, launch with `tegrastats:=false`.

## Install

See [docs/01_install.md](../docs/01_install.md) (one `colcon build` for the three packages of this repository).

## Run with a simulator

Complete commands, with the safety gate between the keyboard and the robot: [docs/02_build_a_map.md](../docs/02_build_a_map.md). In short, for the Nova Carter in Isaac Sim:

1. Isaac Sim playing, and the machine that runs the mapping seeing its ROS 2 topics. The simulator must publish the lidar point cloud, the odometry and the TF, and listen for velocity commands.
2. Terminal 1: `ros2 launch evr_bringup mapping.launch.py cloud_topic:=/front_3d_lidar/lidar_points odom_topic:=/chassis/odom base_frame:=base_link` (add `tegrastats:=false` outside a Jetson).
3. Terminal 2 (gate), from the repository folder: `bash gate_nova_carter.sh auto` in simulation (it releases itself after 3 s), or `bash gate_nova_carter.sh` and release it by hand with `ros2 service call /safety/acknowledge std_srvs/srv/Trigger` (terminal 3).
4. Terminal 3 (keyboard, **into the gate**): `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw`
5. RViz: `rviz2 -d evr_bringup/rviz/mapping_nova_carter.rviz --ros-args -p use_sim_time:=true`. The layout file is in the repository: if RViz runs on another machine (your PC, for example), copy that file there first.
   Tick `/rtabmap/map` in the displays panel to see the 2D map.
6. Drive through the room (straight lines, slow turns, about 0.2 m/s and 0.3 rad/s), then **one Ctrl+C** in terminal 1.

Result: `~/evr_runs/mapping_<date>/` (shortcut `~/evr_runs/latest`): `map.pgm`, `map.yaml`, `rtabmap.db`, `run_info.json`, `tegrastats.csv`, `tegrastats.log`, plus `events.csv` (first odometry, first map, motion start and stop) and `speed.csv` (robot speed and simulation time).

## Metrics: plot and table

The load logger starts with the mapping (`~/evr_runs/mapping_<date>/`) and with the navigation (`ros2 launch evr_navigation navigation.launch.py`, `~/evr_runs/navigation_<date>/`). In navigation the launch file also starts `speed_logger`, which writes `speed.csv` (speed and simulated time) next to it. The load logger has no ROS dependency, so it can also be started alone at any time: `ros2 run evr_bringup tegrastats_logger --out <folder> [--duration <seconds>]`.

Idle reference (Jetson without mapping, 60 s):

```bash
ros2 run evr_bringup tegrastats_logger --out ~/evr_runs/baseline_idle --duration 60
```

Plot and table (needs `python3-matplotlib` and `numpy`; on the Jetson or on another machine):

```bash
python3 scripts/plot_run.py ~/evr_runs/latest --baseline ~/evr_runs/baseline_idle
```

Output in the run folder: `plot.png`, `metrics.json`, `metrics.md` (mean / p95 / max per phase, RAM growth in MiB/min).

**Reading the numbers.** `tegrastats` follows the Jetson's wall clock, while the mapping follows the simulator's clock. `speed.csv` holds the simulation time (`sim_time_s`, read from `/odom`), from which `plot_run.py` computes the simulator's **real-time factor** (1 = real time). Below 1, the Jetson receives less data per second than on a real robot, so its load is **underestimated**. Always quote the real-time factor next to the load figures. RViz should run off the Jetson for clean measurements.

## Arguments

| Argument | Default | Role |
|---|---|---|
| `out_dir` | `~/evr_runs` | root folder of the runs |
| `run_name` | `mapping` | prefix of the run folder |
| `icp_voxel` | `0.05` | `Icp/VoxelSize` (m) |
| `extra_args` | empty | extra RTAB-Map options |
| `autosave_s` | `30` | map autosave period in seconds (0 = off) |
| `tegrastats` | `true` | enable the load log |
| `tegrastats_cmd` | `tegrastats` | e.g. `"sudo tegrastats"` if permissions are missing |
| `cloud_topic` | `/point_cloud` | lidar `PointCloud2` topic (Nova Carter: `/front_3d_lidar/lidar_points`) |
| `odom_topic` | `/odom` | odometry topic (Nova Carter: `/chassis/odom`) |
| `base_frame` | `base_link` | robot base frame |

The three robot arguments (`cloud_topic`, `odom_topic`, `base_frame`) must match your robot: with the defaults, RTAB-Map waits for topics that nobody publishes.

## Checks while running

- Terminal 1 prints "first map received" once the robot has moved.
- `ros2 topic hz /rtabmap/map`: messages arrive. `/rtabmap/info` around 0.4 Hz means the processing keeps up.
- `tail -f ~/evr_runs/latest/tegrastats.csv`: the load log is being written.

## Troubleshooting

- `ros2 topic list` shows nothing: every terminal needs the workspace sourced and the same `RMW_IMPLEMENTATION` as the simulator side. `ros2 daemon stop` clears a stale daemon.
- No map received: the robot has not moved, or RTAB-Map added no node. Check that the simulator is playing, and `use_sim_time`.
- `tegrastats` refused: relaunch with `tegrastats_cmd:="sudo tegrastats"`. Without `tegrastats` on the machine, the load log is skipped with a message.

License: Apache-2.0.
