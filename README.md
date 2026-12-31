# Simulated robot, real compute

**Run on the final hardware as early as possible. Even before the robot exists.** 🤖

[![Architecture: Isaac Sim on a workstation, mapping, navigation and a safety gate on a Jetson Orin NX](assets/architecture.png)](assets/architecture.png)

[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E)
![Hardware](https://img.shields.io/badge/Hardware-Jetson_Orin_NX_8GB-76B900)

## Overview

This repository is a **processor-in-the-loop test bench** for mobile-robot software: the software runs on the real target computer, a Jetson Orin NX, while the robot and its sensors are simulated in Isaac Sim on a workstation. The two are linked over Wi-Fi with ROS 2 and Zenoh.

The point: see what the software does on the target board, with a safety envelope around it, **before** the robot exists.

> **Have a robotics project? Let's talk about it and how to integrate it.**
>
> [![Book a 30-minute call](https://img.shields.io/badge/Book_a_30--minute_call-006BFF?style=for-the-badge)](https://calendly.com/mickael-evr-consulting/30min) [![Message me on LinkedIn](https://img.shields.io/badge/Message_me_on_LinkedIn-0A66C2?style=for-the-badge)](https://www.linkedin.com/in/mickael-evrard/)

| Module | What it does |
|---|---|
| [`evr_bringup`](evr_bringup) | Lidar-only mapping (RTAB-Map) on the Jetson, driven through the safety gate, with a built-in load logger (CPU, GPU, RAM, temperature, power) |
| [`evr_navigation`](evr_navigation) | Localization on the saved map (RTAB-Map) and navigation (Nav2), every command going through the safety gate, with the same load logger |
| [`evr_safety`](evr_safety) | Application-level safety gate between the command source and the robot, in mapping as in navigation: zero velocity on fault, latched until an explicit acknowledgement |

**What this is not:** a production system, a certified safety function, or a benchmark. Limits are stated next to each result.

## Start here: three steps

[![From the built packages: map, then navigate on the saved map as often as you like, or map again](assets/workflow.png)](assets/workflow.png)

| Step | What you do | Page |
|---|---|---|
| 0 | Meet the robot and its sensors: what is simulated, what was measured, what the software expects from any robot | [docs/00_robot_and_sensors.md](docs/00_robot_and_sensors.md) |
| 1 | Build a map | [docs/02_build_a_map.md](docs/02_build_a_map.md) |
| 2 | Navigate on that map, through the safety gate | [docs/03_navigate.md](docs/03_navigate.md) |

Install the packages first: [docs/01_install.md](docs/01_install.md). When something does not show or does not move, write to me on LinkedIn: I know the usual causes.

**What you can do alone, and what we do together.** The packages and scripts run on any Ubuntu 24.04 machine with ROS 2 Jazzy, next to a simulator or a robot that publishes a lidar point cloud and the odometry. The set-up behind the demo (the Jetson, the simulator on a workstation, and the Wi-Fi link between them) is **not published: I set it up together with you on a call** (write to me on LinkedIn).

## Mapping on a Jetson

![Demo: robot camera view, live lidar point cloud, map being built on the Jetson](assets/demo.gif)

RTAB-Map builds a 2D occupancy map from the lidar alone, on the Jetson, while the robot drives in the simulator.

[![Mapping dataflow: lidar, odometry and TF reach RTAB-Map on the Jetson, which writes the map and the database into a run folder next to the load log; the keyboard goes through the safety gate to the robot](assets/dataflow_mapping.png)](assets/dataflow_mapping.png)

- **In:** a lidar point cloud and the odometry. Only these cross the Wi-Fi link: camera images do not fit.
- **Out:** the map (an image and a YAML file that Nav2 reads) and the RTAB-Map database, in a run folder.
- **Measured on the board:** every mapping and navigation run also logs the Jetson's own load (CPU, GPU, RAM, temperature, power) in its run folder, with a plot and a table.

![Jetson load during a mapping run: CPU, memory, power, temperature, robot speed and simulator real-time factor](assets/metrics_panel.png)

*What the logged data can show: the Jetson's load during a mapping run of the Nova Carter (3 s averages of the run's CSV files, rendered afterwards; the renderer is not part of this repository).*

Step by step: [docs/02_build_a_map.md](docs/02_build_a_map.md).

## Navigate on a Jetson

![Demo: the robot in Isaac Sim, the navigation view in RViz (costmaps, plan, lidar), and the Jetson's load in the corner](assets/navigation.gif)

RTAB-Map localizes the robot on the saved map, Nav2 plans and drives, and **every command goes through the safety gate** before it reaches the robot.

[![Navigation dataflow: RTAB-Map localizes the robot on the saved map, a 2D scan is cut from the lidar cloud, Nav2 plans and drives from a goal, and every command goes through the safety gate to the robot](assets/dataflow_navigation.png)](assets/dataflow_navigation.png)

| | Verified (Nova Carter, Isaac Sim) | Not verified |
|---|---|---|
| Localization | the `map` frame and `map -> odom` from RTAB-Map on the saved map | |
| Navigation | a 1.5 m goal; patrol legs of up to 5 m; everything through the gate | a complete patrol (5 of 9 legs were reached in the only run so far); obstacle avoidance, with no obstacle in the scene yet; the robot footprint is still a placeholder |

The first navigation attempts failed for **several different reasons that looked the same** (the robot does not move, or no map appears): arguments silently ignored by a launch file, a frame with two parents, a missing 2D scan, a latched gate. If you run into one of these, or into something else, write to me on LinkedIn: telling them apart is quick once you know where to look.

Step by step: [docs/03_navigate.md](docs/03_navigate.md).

## Safety gate

The gate sits between whatever produces velocity commands (teleop, Nav2, mission logic) and the robot, and it is the only path to the robot. It starts latched, outputs zero velocity when the lidar, the odometry or the TF stop arriving (or when a command is not a finite number), clamps excessive speeds, and releases only on an explicit acknowledgement. Its status is published as a standard `DiagnosticStatus` on `/safety/status`.

[![Safety gate: lidar, odometry and TF must keep arriving; a fault latches a stop that only a person releases; a missing command holds at zero and resumes by itself](assets/safety_gate.png)](assets/safety_gate.png)

- **Tested:** the gate is a C++ node. 25 unit tests on its decision logic, and 50 checks of the running node against a stand-in robot that cuts the lidar, the odometry, the TF and the command one at a time (the script is in the repository). The first, Python version was also run on the Jetson on 10/11/2026; **the C++ node has not been run on the Jetson yet**. What was checked, where, and what is **not** claimed: [`evr_safety/SAFETY.md`](evr_safety/SAFETY.md).
- **Simulation only:** an opt-in mode acknowledges by itself after a few seconds of healthy inputs, so that a simulated session can restart without a human. Never use it on a physical robot.
- **Limits:** not a certified safety function; user-space code on Ubuntu, not a real-time kernel; not tried on a physical robot; it assumes the robot has its own low-level safety (emergency stop, command timeout); it does not detect obstacles yet.

## The robot

The reference robot is the **Nova Carter** model shipped with Isaac Sim: differential drive, 3D lidar. What is simulated, what was measured on it and what the software expects from any robot is in [docs/00_robot_and_sensors.md](docs/00_robot_and_sensors.md).

The robot model is third-party content and is **not** redistributed here; the packages only need a simulator that publishes a lidar point cloud and odometry.

## Repository layout

| Path | Content |
|---|---|
| [`evr_bringup/`](evr_bringup) | ROS 2 package: RTAB-Map mapping launch, map keeper, Jetson load logger (used in mapping and navigation), plotting script, RViz configuration |
| [`evr_navigation/`](evr_navigation) | ROS 2 package: RTAB-Map localization and Nav2 launch files, parameters, RViz layouts, the robot [interface contract](evr_navigation/INTERFACE.md) |
| [`evr_safety/`](evr_safety) | ROS 2 package: safety gate, its configuration, core tests and [`SAFETY.md`](evr_safety/SAFETY.md) |
| [`docs/`](docs) | the step pages: robot and sensors, install, mapping, navigation |
| `*.sh` at the root | `nav_nova_carter.sh`, `gate_nova_carter.sh`, `scan_nova_carter.sh`, `waypoints_nova_carter.sh`, `check_goal_nova_carter.sh`, `check_nav_rtabmap.sh` |
| [`results/`](results) | Raw logs of the runs so far and of the safety test session (no analysis published yet) |
| [`assets/`](assets) | Images and demo |

Reference platform: reComputer Orin NX 8 GB, JetPack 7.2 (Ubuntu 24.04), ROS 2 Jazzy; simulator: Isaac Sim 6.0.1 on Windows. Nothing in the build is specific to the Jetson, so the packages should run on any ROS 2 Jazzy machine (only tested on the Jetson here); only the load logger relies on `tegrastats` (shipped with JetPack).

## Next steps

1. Test obstacle avoidance with obstacles in the scene and a measured robot footprint; then autonomous exploration with a degraded mode and a return to a safe spot.
2. Detect and recognize objects.
3. Remember them on the map.
4. Pick them up, maybe with an arm.

## License

Apache License 2.0, see [LICENSE](LICENSE).

---

Questions, or want the Jetson and network set-up done together? Message me on LinkedIn.

#ROS2 #IsaacSim #Jetson #Robotics #EdgeAI
