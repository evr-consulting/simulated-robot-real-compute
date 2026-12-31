"""RTAB-Map localization (frozen database) + Nav2, mode A: click a 2D goal in RViz.

    ros2 launch evr_navigation navigation.launch.py database_path:=<path>/rtabmap.db

Written for ROS 2 Jazzy, Nav2 1.3. What was verified, and with which robot: docs/03_navigate.md ("Status").

What it starts:
  - localization.launch.py (RTAB-Map, localization mode: publishes map -> odom and /rtabmap/map)
  - Nav2: controller_server, planner_server, behavior_server, bt_navigator, lifecycle manager
    (no map_server and no AMCL: the map and the map -> odom transform come from RTAB-Map)
  - optionally RViz (rviz:=true; off by default because the Jetson is usually driven over SSH: open
    rviz/navigation_nova_carter.rviz on the workstation, with use_sim_time:=true)
  - the Jetson load log (tegrastats_logger of evr_bringup) in ~/evr_runs/navigation_<date>/tegrastats.csv,
    with the robot speed and simulated time (speed_logger) in speed.csv next to it,
    skipped with a message when tegrastats does not exist (not a Jetson); tegrastats:=false turns it off.
    Plot it with: python3 evr_bringup/scripts/plot_run.py ~/evr_runs/navigation_<date>

Command path: Nav2 publishes /cmd_vel; it is remapped to cmd_vel_raw, which is the INPUT of the safety
gate (evr_safety). Start the gate separately: ros2 launch evr_safety safety_gate.launch.py
Nothing here may publish to /cmd_vel (the robot input): check with `ros2 topic info -v /cmd_vel`
(one publisher only, the gate).
"""

import os
import shutil
from datetime import datetime

from ament_index_python.packages import (PackageNotFoundError, get_package_prefix,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_logger(context, *args, **kwargs):
    """Jetson load log during navigation: same logger as in mapping, in its own run folder.
    It never touches ~/evr_runs/latest (the shortcut to the latest MAPPING run, used to find the map)."""
    if LaunchConfiguration("tegrastats").perform(context).lower() != "true":
        return []
    cmd = LaunchConfiguration("tegrastats_cmd").perform(context)
    if shutil.which(cmd.split()[-1]) is None:
        return [LogInfo(msg="tegrastats not found (not a Jetson): the load log is skipped. "
                            "Launch with tegrastats:=false to silence this message.")]
    try:
        get_package_prefix("evr_bringup")
    except PackageNotFoundError:
        return [LogInfo(msg="Package evr_bringup not found: the load log is skipped.")]
    out_dir = os.path.expanduser(LaunchConfiguration("out_dir").perform(context))
    run_dir = os.path.join(out_dir, f"{LaunchConfiguration('run_name').perform(context)}_"
                                    f"{datetime.now().strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(run_dir, exist_ok=True)
    return [
        LogInfo(msg=f"Load log: {run_dir}/tegrastats.csv"),
        Node(package="evr_bringup", executable="tegrastats_logger", name="tegrastats_logger",
             output="screen", emulate_tty=True, arguments=["--out", run_dir, "--cmd", cmd]),
        # robot speed and simulated time (speed.csv): lets the plot show the speed and the real-time factor
        Node(package="evr_bringup", executable="speed_logger", name="speed_logger", output="screen",
             parameters=[{"out_dir": run_dir, "odom_topic": LaunchConfiguration("odom_topic"),
                          "use_sim_time": False}]),
    ]


def generate_launch_description():
    share = get_package_share_directory("evr_navigation")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "localization.launch.py")),
        launch_arguments={
            "database_path": LaunchConfiguration("database_path"),
            "use_sim_time": use_sim_time,
            "tf_tolerence": LaunchConfiguration("tf_tolerence"),
            "extra_args": LaunchConfiguration("extra_args"),
            "initial_pose_file": LaunchConfiguration("initial_pose_file"),
            "cloud_topic": LaunchConfiguration("cloud_topic"),
            "odom_topic": LaunchConfiguration("odom_topic"),
            "base_frame": LaunchConfiguration("base_frame"),
        }.items())

    # Both servers publish velocity commands: send them to the gate input, never to the robot.
    to_gate = [("cmd_vel", "cmd_vel_raw")]
    common = {"output": "screen", "parameters": [params_file, {"use_sim_time": use_sim_time}]}

    nav2_nodes = [
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             remappings=to_gate, **common),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", **common),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server",
             remappings=to_gate, **common),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", **common),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", **common),
    ]

    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz", output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("rviz")))

    return LaunchDescription([
        DeclareLaunchArgument("database_path", description="Existing rtabmap.db to localize on"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(share, "config", "nav2_nova_carter.yaml")),
        DeclareLaunchArgument("tf_tolerence", default_value="0.5",
                              description="RTAB-Map map->odom stamp tolerance (s), see localization.launch.py"),
        DeclareLaunchArgument("initial_pose_file", default_value=os.path.join(share, "config", "initial_pose.yaml"),
                              description="YAML with the robot start pose in the map"),
        DeclareLaunchArgument("extra_args", default_value="", description="Extra RTAB-Map arguments (localization)"),
        # Robot-specific inputs of RTAB-Map, passed to localization.launch.py (same defaults as there).
        DeclareLaunchArgument("cloud_topic", default_value="/point_cloud", description="Lidar PointCloud2 topic"),
        DeclareLaunchArgument("odom_topic", default_value="/odom", description="Odometry topic"),
        DeclareLaunchArgument("base_frame", default_value="base_link", description="Robot base frame"),
        DeclareLaunchArgument("rviz", default_value="false", description="Start RViz here (needs a display)"),
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(share, "rviz", "navigation_nova_carter.rviz")),
        DeclareLaunchArgument("tegrastats", default_value="true", description="Jetson load log (tegrastats)"),
        DeclareLaunchArgument("tegrastats_cmd", default_value="tegrastats", description='e.g. "sudo tegrastats"'),
        DeclareLaunchArgument("out_dir", default_value="~/evr_runs", description="Root folder of the runs"),
        DeclareLaunchArgument("run_name", default_value="navigation", description="Run name (folder prefix)"),
        localization,
        *nav2_nodes,
        rviz,
        OpaqueFunction(function=_load_logger),
    ])
