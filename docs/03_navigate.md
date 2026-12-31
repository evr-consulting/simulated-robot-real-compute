# Step 2: navigate on the map

RTAB-Map localizes the robot on the map from step 1 (frozen: it is not updated), and Nav2 plans and drives, through the safety gate. Every command from Nav2 goes to `cmd_vel_raw`; only the gate talks to the robot.

## Before you start

- A map database from [step 1](02_build_a_map.md) (`rtabmap.db`).
- The robot must start **at the pose where the mapping run started**. `evr_navigation/config/initial_pose.yaml` says `0 0 0` in the `map` frame, which is right if the robot is at its start pose. If it is elsewhere, RTAB-Map starts localized at the wrong place and the map is shifted.
- With the simulator: start it fresh (Stop, then Play), and **never press Stop afterwards**. Stop resets `/clock` to 0, which breaks Nav2 time, and puts the robot back at its start. A pause longer than about a second also makes the gate latch.

## Start-up order (Nova Carter in Isaac Sim)

Every terminal needs ROS 2 and the workspace sourced ([01_install.md](01_install.md)). From the repository folder:

| # | Command | Check |
|---|---|---|
| 1 | simulator: Stop, then Play | `ros2 topic hz /clock` |
| 2 | `bash nav_nova_carter.sh [path/to/rtabmap.db]` (default: `~/evr_runs/latest/rtabmap.db`) | wait 30 s, then `ros2 run tf2_ros tf2_echo map odom --ros-args -p use_sim_time:=true` answers |
| 3 | the safety gate: `bash gate_nova_carter.sh auto` (simulation) or `bash gate_nova_carter.sh` (manual, see below) | `ros2 topic echo /safety/status --once` |
| 4 | `bash scan_nova_carter.sh`, in its own terminal: **leave it running** (it turns the 3D lidar cloud into the flat `/scan` that Nav2 needs, [details below](#step-4-in-detail-the-2d-scan)) | `ros2 topic hz /scan` about 5 Hz; `ros2 topic hz /local_costmap/costmap` about 2 Hz |
| 5 | RViz **last**: `rviz2 -d evr_navigation/rviz/navigation_nova_carter.rviz --ros-args -p use_sim_time:=true` | map, scan, costmaps and the robot footprint appear |
| 6 | a goal (below) | the robot moves |

After a Stop/Play of the simulator, or if the robot is not at the start pose, restart steps 2 to 5.

**The gate, two ways.** With `auto` (simulation only) it releases itself 3 s after the inputs are healthy. Without `auto` it starts stopped and waits for you: start it with `bash gate_nova_carter.sh`, then run `ros2 service call /safety/acknowledge std_srvs/srv/Trigger` in another terminal. On a physical robot, a person always releases the gate ([SAFETY.md](../evr_safety/SAFETY.md)).

**RViz** reads the layout file `evr_navigation/rviz/navigation_nova_carter.rviz` from the repository: if it runs on another machine than the clone (your PC, for example), copy that file there first, or download it from GitHub.

**Load log.** Step 2 also records, on a Jetson only (it needs `tegrastats`), the Jetson's load and the robot's speed in `~/evr_runs/navigation_<date>/`: `tegrastats.csv` (CPU, GPU, memory, temperature, power) and `speed.csv` (speed and simulated time). `tegrastats:=false` on the launch file turns it off. The shortcut `~/evr_runs/latest` is not touched: it stays the latest **map**.

**For another robot**, replace step 2 by the launch file with your three topics and your own Nav2 parameter file (start from `nav2_nova_carter.yaml`: topics, speeds and footprint are robot specific):

```bash
ros2 launch evr_navigation navigation.launch.py database_path:=~/evr_runs/latest/rtabmap.db \
  cloud_topic:=<PointCloud2 topic> odom_topic:=<Odometry topic> base_frame:=base_link \
  params_file:=<your Nav2 yaml> initial_pose_file:=<your initial pose yaml>
```

Leaving out `cloud_topic`, `odom_topic` or `base_frame` fails **silently** (RTAB-Map listens to its default topics, `/point_cloud` and `/odom`, and publishes no `map` frame).

## Step 4 in detail: the 2D scan

Mapping (step 1) did not need this: RTAB-Map reads the 3D lidar cloud directly. Navigation does: the Nav2 costmaps, which hold the obstacles around the robot, read a **flat 2D scan on `/scan`**, and the Nova Carter scene publishes only the 3D cloud. `scan_nova_carter.sh` starts the standard `pointcloud_to_laserscan` node, which slices the cloud into that flat scan. There is nothing to configure: start it in its own terminal at step 4 and leave it running until you stop the navigation (Ctrl+C). Without it, Nav2 plans on the static map only and the local costmap looks empty. A robot that already publishes a 2D `/scan` does not need this step.

The slice is 0.30 m below to 0.10 m above the lidar (which is 0.526 m above `base_link`), full circle, 0.45 to 12 m. Two consequences:

- the floor is rejected whatever the exact height of `base_link` (a flat floor is at least 0.526 m below the lidar);
- **obstacles lower than about 0.23 m above the floor are not seen.**

The alternative is to give Nav2 the 3D cloud directly (a voxel layer on a `PointCloud2`): it is not limited to one slice, but it needs more computing and a way to ignore the floor, and it has not been tried here.

## Sending goals

- **In RViz:** the *2D Goal Pose* tool.
- **One goal, with a report:** `bash check_goal_nova_carter.sh [distance_m]` sends a goal straight ahead (default 1.5 m) and saves the evidence in a text file.
- **A patrol:** `bash waypoints_nova_carter.sh [loops]` drives a **square to the right of the robot** and back to the start, then again (default 3 loops, 0 = until Ctrl+C). `SIDE=<metres>` sets the side (default 3, up to 6). Each waypoint faces the next one, and a goal that fails does not stop the others. The whole square must lie inside the **mapped, free** area; the coordinates assume a fresh simulation with the robot at the map origin, facing +x (in ROS the right of the robot is -y).

## Metrics

After a navigation (stop it with Ctrl+C first, so the files are complete), plot the run against the machine at rest:

```bash
python3 evr_bringup/scripts/plot_run.py ~/evr_runs/navigation_<date> --baseline ~/evr_runs/baseline_idle
```

This writes `plot.png`, `metrics.json` and `metrics.md` in the run folder: the load curves with the robot's speed and the simulator's real-time factor under them (measure `baseline_idle` once, see [02_build_a_map.md](02_build_a_map.md#metrics)). Always quote the real-time factor next to the load figures.

## What you should see, and what the errors mean

A goal ends with `Goal finished with status: SUCCEEDED`, or an `error_code`:

| Code | Name | Usual cause here |
|---|---|---|
| 105 | `FAILED_TO_MAKE_PROGRESS` | the robot does not move: the gate is latched or an input is stale (`/safety/status`), or the simulator is paused |
| 206 / 208 | `GOAL_OCCUPIED` / `NO_VALID_PATH` | the goal is outside the mapped area or inside an obstacle |
| 102 | `TF_ERROR` | a transform the controller needs cannot be resolved (a frame with two parents, a missing link, or `use_sim_time` missing): `bash check_goal_nova_carter.sh` tells which |

The simulator ran at about half real time, so a metre takes about 8 real seconds: the patrol cancels a waypoint after 90 real seconds (`LEG_TIMEOUT=<seconds>` changes it).

## Status

Verified with the Nova Carter: the `map` frame and `map -> odom`, a 1.5 m goal, and patrol legs of up to 5 m, all through the gate. In the only patrol run so far (older waypoints, 5 m legs), 5 of 9 legs succeeded; the others were most probably an 11 m diagonal that exceeded the timeout and a goal outside the free area. The square route above replaces those waypoints and **has not been run end to end yet**. Not verified: obstacle avoidance (no obstacle has been placed in the scene), and the robot footprint (a placeholder, not measured yet).

See also [`evr_navigation`](../evr_navigation/README.md) and [`evr_safety/SAFETY.md`](../evr_safety/SAFETY.md).
