"""RTAB-Map in localization mode on an existing (frozen) database.

Differences from evr_bringup/launch/mapping.launch.py:
  - NO --delete_db_on_start (the database must not be erased);
  - `database_path` points to an EXISTING database (no new run folder);
  - `localization:=true` is passed to rtabmap_launch.

Example:
  ros2 launch evr_navigation localization.launch.py database_path:=~/evr_runs/latest/rtabmap.db
"""
import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter

# Keep in sync with evr_bringup/launch/mapping.launch.py (same ICP parameters).
BASE_ARGS = ("--Reg/Strategy 1 --Reg/Force3DoF true --Optimizer/Slam2D true "
             "--Icp/PointToPlane true --Icp/MaxCorrespondenceDistance 0.5 "
             "--RGBD/NeighborLinkRefining true --Grid/Sensor 0 --Grid/RangeMax 15 "
             "--Grid/MaxObstacleHeight 1.5 --Rtabmap/DetectionRate 1")


def _launch_setup(context, *args, **kwargs):
    db_path = os.path.expanduser(LaunchConfiguration("database_path").perform(context))
    if not os.path.isfile(db_path):
        raise RuntimeError(
            f"database_path does not exist: {db_path}. "
            "Localization needs a database made by a mapping run (evr_bringup).")

    icp_voxel = LaunchConfiguration("icp_voxel").perform(context)
    extra = LaunchConfiguration("extra_args").perform(context).strip()
    voxel = "" if "--Icp/VoxelSize" in extra else f"--Icp/VoxelSize {icp_voxel}"
    rtabmap_args = " ".join(s for s in [BASE_ARGS, voxel, extra] if s)

    rtabmap_launch = os.path.join(
        get_package_share_directory("rtabmap_launch"), "launch", "rtabmap.launch.py")
    tol = float(LaunchConfiguration("tf_tolerence").perform(context))
    # rtabmap_launch has no argument for tf_tolerance (it stays at 0.1): set it as a ROS parameter
    # for the nodes started inside this group only. Both spellings: undeclared ones are ignored.
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rtabmap_launch),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time").perform(context),
            "rtabmap_viz": "false",
            "depth": "false",
            "subscribe_scan_cloud": "true",
            "scan_cloud_topic": LaunchConfiguration("cloud_topic").perform(context),
            "odom_topic": LaunchConfiguration("odom_topic").perform(context),
            "visual_odometry": "false",
            "frame_id": LaunchConfiguration("base_frame").perform(context),
            "approx_sync": "true",
            "qos": "2",
            "localization": "true",
            "database_path": db_path,
            "rtabmap_args": rtabmap_args,
        }.items())
    actions = [GroupAction([SetParameter(name="tf_tolerance", value=tol),
                            SetParameter(name="tf_tolerence", value=tol), include])]

    # Initial pose (config/initial_pose.yaml): RTAB-Map does not start from the map origin by itself.
    pose_file = os.path.expanduser(LaunchConfiguration("initial_pose_file").perform(context))
    if os.path.isfile(pose_file):
        with open(pose_file) as f:
            cfg = yaml.safe_load(f) or {}
        if cfg.get("enabled", True):
            yaw = float(cfg.get("yaw", 0.0))
            msg = ("{header: {frame_id: %s}, pose: {pose: {position: {x: %f, y: %f, z: 0.0}, "
                   "orientation: {x: 0.0, y: 0.0, z: %f, w: %f}}}}"
                   % (cfg.get("frame_id", "map"), float(cfg.get("x", 0.0)), float(cfg.get("y", 0.0)),
                      math.sin(yaw / 2.0), math.cos(yaw / 2.0)))
            actions.append(TimerAction(
                period=float(cfg.get("delay_s", 10.0)),
                actions=[ExecuteProcess(
                    cmd=["ros2", "topic", "pub", "--once", "/rtabmap/initialpose",
                         "geometry_msgs/msg/PoseWithCovarianceStamped", msg],
                    output="screen")]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("database_path", description="Existing rtabmap.db to localize on"),
        DeclareLaunchArgument("icp_voxel", default_value="0.05", description="Icp/VoxelSize (m)"),
        DeclareLaunchArgument("extra_args", default_value="", description="Extra RTAB-Map arguments"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("cloud_topic", default_value="/point_cloud", description="Lidar PointCloud2 topic"),
        DeclareLaunchArgument("odom_topic", default_value="/odom", description="Odometry topic"),
        DeclareLaunchArgument("base_frame", default_value="base_link", description="Robot base frame"),
        DeclareLaunchArgument("tf_tolerence", default_value="0.5",
                              description="RTAB-Map map->odom stamp tolerance (s, written like this in rtabmap_launch). "
                                          "Slow simulator (RTF < 1): scans are newer than the last map->odom without it."),
        DeclareLaunchArgument("initial_pose_file",
                              default_value=os.path.join(get_package_share_directory("evr_navigation"),
                                                         "config", "initial_pose.yaml"),
                              description="YAML with the start pose in the map (see config/initial_pose.yaml)"),
        OpaqueFunction(function=_launch_setup),
    ])
