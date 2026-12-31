# Interface contract

What a robot (real or simulated) must provide for these packages to work.
The values in the Nova Carter table were measured on the running simulator; nothing here is guessed.

What the packages expect, whatever the robot:

| Role | Topic | Type | Note |
|---|---|---|---|
| Lidar point cloud | robot specific (`cloud_topic`) | `sensor_msgs/PointCloud2` | RTAB-Map input; its `frame_id` needs a transform to `base_frame` in `/tf` |
| Odometry | robot specific (`odom_topic`) | `nav_msgs/Odometry` | `odom` -> `base_frame` |
| Transforms | `/tf` | `tf2_msgs/TFMessage` | one tree, one parent per frame: `map` -> `odom` comes from RTAB-Map, nothing else above `odom` |
| Simulated clock | `/clock` | `rosgraph_msgs/Clock` | `use_sim_time` everywhere in simulation |
| Raw command (gate input) | `cmd_vel_raw` | `geometry_msgs/Twist` | Nav2, teleop, behavior tree, AI publish here |
| Filtered command (gate output) | `/cmd_vel` | `geometry_msgs/Twist` | the only input of the robot; the gate is its only publisher |
| Safety status | `/safety/status` | `diagnostic_msgs/DiagnosticStatus` | read by the mission logic |
| Acknowledge | `/safety/acknowledge` | service `std_srvs/Trigger` | human only |

The measured values for the Nova Carter are in the second table below.

## Points to resolve
- **One parent for `odom`.** If the simulator publishes `world` -> `odom` while RTAB-Map publishes `map` -> `odom`, `map` -> `base_link` cannot be resolved and every Nav2 goal ends with `error_code 102`. A robot plugged in must give `odom` a single parent: `map` -> `odom` from RTAB-Map, `odom` -> `base_link` from its odometry, nothing else above `odom`.
- **Lidar frame.** A real robot normally has a lidar frame and a static transform to `base_link`; both must be in `/tf`.
- **Scan range limit.** A 2D scan can have a `range_max` of 100 m or more. Nav2 costmaps must get their own, much shorter, range limits in the parameter files (a few meters), otherwise they ray-trace over the full range.
- **Real vs simulated time.** At a real-time factor of 0.45, every rate seen on the Jetson is about 0.45 times the simulated one. Timeouts of the safety gate are in real seconds.

## Checks before plugging another robot
- Lidar type: 3D point cloud or 2D scan.
- QoS: a best-effort publisher and a reliable subscriber do not connect, without any visible error.
- Frame names: `base_link` or `base_footprint`, `odom`, `map`.
- Command type: `Twist` or `TwistStamped` (to check for Jazzy).
- Speed limits and robot dimensions: robot specific, set in parameter files.
- Timestamps: simulated or real clock.

## Nova Carter (Isaac Sim), measured 20/12/2026

| Role | Topic | Type | Rate | Frame / note |
|---|---|---|---|---|
| Lidar point cloud | `/front_3d_lidar/lidar_points` | `sensor_msgs/PointCloud2`, reliable | 5.7 to 5.9 Hz real time | `header.frame_id` = `front_3d_lidar` (NOT `base_link`); the lidar is at x = -0.232 m, y = 0, z = +0.526 m in `base_link`, no rotation |
| 2D scan | none | n/a | n/a | not published by the scene; made from the cloud with `pointcloud_to_laserscan` (`scan_nova_carter.sh`) |
| Odometry | `/chassis/odom` | `nav_msgs/Odometry`, reliable | n/a | `odom` -> `base_link` |
| Transforms | `/tf` | `tf2_msgs/TFMessage` | about 60 Hz | one tree: `odom` -> `base_link` -> robot parts and every sensor frame; each frame has one parent; no `/tf_static` |
| Command | `/cmd_vel` | `geometry_msgs/Twist`, reliable, depth 10 | n/a | 1 subscriber (the differential drive); Nav2 publishes on `cmd_vel_raw`, the gate publishes `/cmd_vel` |

Not measured yet: the robot footprint relative to the `base_link` axes (the Nova Carter parameter file holds a placeholder), and obstacles lower than about 0.23 m are outside the scan slice.

## Rule for anything that publishes to `cmd_vel_raw`
The gate keeps a command for `cmd_timeout_s` = 0.5 s **real time** (`evr_safety/config/safety_gate.yaml`). After that it outputs zero with `CMD_STALE` (level WARN, no latch, automatic resume). Consequences:
- A command must be **re-published continuously**, at least every 0.2 s real time (5 Hz minimum, 10 Hz or more recommended). A single message is never enough.
- Keyboard teleop: keep the key pressed (terminal key repeat), or use the teleop repeat option if available.
- Nav2: the controller publishes at `controller_frequency` (20 Hz by default); with a simulator running at RTF 0.45 and `use_sim_time`, that is about 9 Hz real time, still above the minimum. Velocity smoothers and collision monitors must stay above it too.
- Mission scripts (back up 0.6 m, spin, ...): publish in a loop at 10 Hz for the whole manoeuvre, then publish zero. Timers on simulated time slow down with the real-time factor.
- Stopping is done by publishing zero or by simply stopping to publish: both end in zero output.
