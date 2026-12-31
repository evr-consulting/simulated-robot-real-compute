# evr_navigation

RTAB-Map localization on a frozen map, then Nav2 navigation on it. Every velocity command goes through the safety gate ([`evr_safety`](../evr_safety)): Nav2 publishes on `cmd_vel_raw`, never directly to the robot.

## Status

| Robot (Isaac Sim) | Verified | Not verified |
|---|---|---|
| Nova Carter | `map` frame and `map -> odom` from the localization; a 1.5 m goal; patrol legs of up to 5 m, all through the safety gate | obstacle avoidance; the robot footprint is a placeholder (not yet measured) |

Step-by-step: [docs/03_navigate.md](../docs/03_navigate.md). If something does not show or does not move, write to me on LinkedIn (see the [main README](../README.md)).

## Use

For the Nova Carter in Isaac Sim, the scripts at the root of the repository fill in the topic names:

```bash
bash nav_nova_carter.sh [path/to/rtabmap.db]     # localization + Nav2 + Jetson load log (default database: ~/evr_runs/latest/rtabmap.db)
bash gate_nova_carter.sh auto                    # safety gate, SIMULATION ONLY auto-acknowledge (or: manual)
bash scan_nova_carter.sh                         # 2D scan made from the 3D cloud (the scene publishes none)
```

For another robot, give the three robot arguments and your own Nav2 parameter file:

```bash
ros2 launch evr_navigation navigation.launch.py \
  database_path:=~/evr_runs/latest/rtabmap.db \
  cloud_topic:=<PointCloud2 topic> odom_topic:=<Odometry topic> base_frame:=base_link \
  params_file:=<your Nav2 yaml> initial_pose_file:=<your initial pose yaml>
```

The launch file also starts the Jetson load logger of `evr_bringup` in `~/evr_runs/navigation_<date>/` (`tegrastats.csv`, and `speed.csv` for the robot's speed and the real-time factor); it is skipped with a message when `tegrastats` does not exist, and `tegrastats:=false` turns it off. `~/evr_runs/latest` is not touched.

**Do not leave `cloud_topic`, `odom_topic` and `base_frame` out.** Their defaults are generic (`/point_cloud`, `/odom`), not the Nova Carter's. `ros2 launch` ignores arguments that a launch file does not declare and says nothing, and RTAB-Map then waits for topics that nobody publishes: no `map` frame, no `map -> odom`, no `/rtabmap/map`.

The robot must start at the pose recorded in `config/initial_pose.yaml` (map frame, default `0 0 0`, the origin of the mapping run).

## Contents

| File | Role |
|---|---|
| `launch/localization.launch.py` | RTAB-Map in localization mode on an existing database |
| `launch/navigation.launch.py` | localization + Nav2 (`rviz:=true` also starts RViz, needs a display) |
| `config/nav2_nova_carter.yaml` | Nav2 parameters for the Nova Carter (DWB controller, costmaps on `/scan` and the RTAB-Map map); default of `params_file` |
| `config/initial_pose.yaml` | pose of the robot in the `map` frame at startup |
| `rviz/navigation_nova_carter.rviz` | RViz layout (map, scan, cloud, costmaps, plans, footprint) |

See [INTERFACE.md](INTERFACE.md) for the topics, types and frames the robot must provide.

License: Apache-2.0.
