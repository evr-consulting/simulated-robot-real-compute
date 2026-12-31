# Step 1: build a map

Lidar-only RTAB-Map mapping, with the load of the machine logged next to it. The map is the input of [step 2](03_navigate.md).

Prerequisite: [01_install.md](01_install.md). On a machine that is not a Jetson, add `tegrastats:=false` to every `mapping.launch.py` command below (only the load logger uses `tegrastats`).

## Run it with a simulator or a robot

You need something that publishes a lidar point cloud, an odometry and the TF `odom` -> `base_link`, and that listens for velocity commands ([what is expected](00_robot_and_sensors.md)). The commands below are for the Nova Carter in Isaac Sim. Every terminal needs ROS 2 and the workspace sourced ([01_install.md](01_install.md)); run them from the repository folder (the one `git clone` created).

**Terminal 1: mapping** (the three robot arguments are the Nova Carter topics).

```bash
ros2 launch evr_bringup mapping.launch.py run_name:=my_map \
  cloud_topic:=/front_3d_lidar/lidar_points odom_topic:=/chassis/odom base_frame:=base_link
```

**Terminal 2: the safety gate**, between the keyboard and the robot. Pick one of the two:

```bash
bash gate_nova_carter.sh auto     # simulation: the gate releases itself 3 s after the inputs are healthy
bash gate_nova_carter.sh          # manual: it starts stopped, you release it in terminal 3
```

**Terminal 3, manual gate only: release it.** The request is refused while the lidar, the odometry or the TF is stale, or while a command is flowing.

```bash
ros2 service call /safety/acknowledge std_srvs/srv/Trigger
```

**Terminal 4: keyboard**, into the gate. Keep the key pressed: a command older than 0.5 s is dropped.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw
```

`auto` is for simulation only: on a physical robot a person always releases the gate ([SAFETY.md](../evr_safety/SAFETY.md)).

For your own robot, pass your three topics and base frame to `mapping.launch.py`. For the gate, copy `evr_safety/config/safety_gate_nova_carter.yaml`, set your topic names in the copy and start it with `ros2 launch evr_safety safety_gate.launch.py config:=<your copy>`.

**RViz** shows the map. Its layout file, `evr_bringup/rviz/mapping_nova_carter.rviz`, is in the repository you cloned: if RViz runs on another machine (your PC, for example), copy that file there first, or download it from GitHub.

```bash
rviz2 -d evr_bringup/rviz/mapping_nova_carter.rviz --ros-args -p use_sim_time:=true
```

Tick `/rtabmap/map` to see the 2D map. Drive slowly, in straight lines with gentle turns (about 0.2 m/s and 0.3 rad/s), for 2 to 3 minutes, come back near the start, then press **Ctrl+C once** in terminal 1.

## What a run leaves

In `~/evr_runs/<run_name>_<date>/` (shortcut `~/evr_runs/latest`):

| File | Content |
|---|---|
| `map.pgm`, `map.yaml` | the 2D occupancy map (`map_server` format) |
| `rtabmap.db` | the RTAB-Map database, the input of step 2 |
| `run_info.json` | duration, map size, cells, number of map updates, the RTAB-Map arguments |
| `tegrastats.csv`, `tegrastats.log` | the Jetson load, once per second |
| `events.csv`, `speed.csv` | first odometry, first map, motion start and stop; robot speed and simulated time |

**The `latest` shortcut moves every time a mapping run starts.** The navigation script reads `latest/rtabmap.db` by default: pass the database explicitly if you started another run since.

## Metrics

Measure the machine at rest first, then plot a run against it:

```bash
ros2 run evr_bringup tegrastats_logger --out ~/evr_runs/baseline_idle --duration 60
python3 evr_bringup/scripts/plot_run.py ~/evr_runs/latest --baseline ~/evr_runs/baseline_idle
```

This writes `plot.png`, `metrics.json` and `metrics.md` in the run folder (needs `python3-matplotlib` and `numpy`). Always quote the simulator's real-time factor next to the load figures: below 1 the machine receives less data per second than on a real robot, and its load is underestimated.

## The reference run

The Nova Carter run of 21/12/2026 ([`results/nova_carter_mapping_2026-12-21`](../results/nova_carter_mapping_2026-12-21)): 456 x 659 cells at 5 cm (about 23 x 33 m), 9 401 occupied cells, 128 map updates, 36 minutes in total of which 6.75 minutes driving, simulator at 0.47 times real time while driving.

Next: [03_navigate.md](03_navigate.md).
