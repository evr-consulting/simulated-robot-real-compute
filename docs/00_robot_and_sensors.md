# The robot and its sensors

Read this first: it tells you what produced the data in [`results/`](../results) and what the software expects from any robot.

The whole set-up on one page: [architecture diagram](../assets/architecture.png).

## What is simulated, what is real

The robot lives in **NVIDIA Isaac Sim 6.0.1** (Windows workstation, RTX GPU). The simulator publishes its sensors as a real driver would. **All sensors are virtual.** What is real: the compute (a Jetson Orin NX 8 GB), the deployment, and the middleware (ROS 2 Jazzy over Wi-Fi). No physical robot has been used yet.

The reference robot is the **Nova Carter** (the differential-drive model shipped with Isaac Sim). Mapping, localization and navigation were run with it; the scripts are named `*_nova_carter.sh`.

## Nova Carter: what was measured

Measured on the Jetson, over Wi-Fi, on 20/12/2026.

| Item | Value |
|---|---|
| Velocity command | `/cmd_vel`, `geometry_msgs/msg/Twist`, one subscriber (the differential drive), reliable, depth 10 |
| Odometry | `/chassis/odom`, `nav_msgs/msg/Odometry`, `odom` -> `base_link`, reliable |
| 3D lidar | `/front_3d_lidar/lidar_points`, `sensor_msgs/msg/PointCloud2`, reliable, 5.7 to 5.9 Hz in real time over two runs; the `frame_id` is `front_3d_lidar`, **not** `base_link` |
| Lidar pose in `base_link` | x = -0.232 m (0.232 m **behind** the origin), y = 0, z = +0.526 m, no rotation |
| TF | one tree: `odom` -> `base_link` -> robot parts, and `base_link` -> every sensor frame (including `front_3d_lidar`). Each frame has exactly one parent. About 60 Hz on `/tf`, no `/tf_static` |
| 2D scan | none: the scene publishes no scan (see [03_navigate.md](03_navigate.md) for how it is made) |
| Clock | `/clock` (simulated time); everything runs with `use_sim_time:=true` |
| Simulator speed | the real-time factor was 0.47 while driving and 0.56 over the whole mapping run ([metrics](../results/nova_carter_mapping_2026-12-21/metrics.md)); the Jetson receives that fraction of the nominal data rate, so its measured load is **underestimated** compared with a real robot |

Not measured yet: the robot footprint relative to `base_link` (the Nova Carter navigation parameters hold a placeholder footprint), and the height of the lidar slice that the 2D scan covers is a first value (obstacles lower than about 0.23 m above the floor are not seen).

## What the software expects from any robot

The packages are not tied to these two robots. A robot (real or simulated) must provide:

| Need | Why |
|---|---|
| a `sensor_msgs/PointCloud2` lidar topic | RTAB-Map mapping and localization (lidar only, no camera) |
| a `nav_msgs/Odometry` topic and the TF `odom` -> `base_link`, with **one parent per frame** | RTAB-Map and the safety gate |
| a `geometry_msgs/Twist` command topic | the only output, behind the safety gate |
| a simulated `/clock` when simulated | every node runs with `use_sim_time` |

The topic names and the base frame are launch arguments (`cloud_topic`, `odom_topic`, `base_frame`). The complete contract, with the measured QoS, is in [`evr_navigation/INTERFACE.md`](../evr_navigation/INTERFACE.md).

## Reference environment

| Part | Version |
|---|---|
| Simulator workstation | Windows, Isaac Sim 6.0.1, ROS 2 Jazzy through Pixi |
| Jetson | reComputer Orin NX 8 GB, JetPack 7.2 (Ubuntu 24.04), ROS 2 Jazzy |
| Link | Wi-Fi (a ceiling of about 19 MB/s was measured: lidar and odometry fit, camera images did not) |

Next: [01_install.md](01_install.md).
