"""Step 0: lidar-only RTAB-Map mapping on the Jetson, with the map saved on shutdown.

Starts, in order:
  1. map_keeper        : subscribes to /rtabmap/map (rtabmap only publishes the map if someone subscribes),
                         writes map.pgm / map.yaml / run_info.json in the run folder
  2. tegrastats_logger : Jetson load log (tegrastats.log + tegrastats.csv)
  3. rtabmap           : preset parameters (BASE + raytracing_noisefilter), database inside the run folder

Teleop and RViz are started separately (see the instructions printed at startup):
the keyboard needs its own terminal, and RViz runs on the workstation.

Stop: ONE Ctrl+C in this terminal, then wait for the end (the .db database and the map are written).

Example:
  ros2 launch evr_bringup mapping.launch.py
  ros2 launch evr_bringup mapping.launch.py run_name:=test1 icp_voxel:=0.05 extra_args:="--Grid/CellSize 0.05"
"""
import os
import shutil
from datetime import datetime

from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            TimerAction)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

# Common RTAB-Map parameters (Icp/VoxelSize is a launch argument).
BASE_ARGS = ("--Reg/Strategy 1 --Reg/Force3DoF true --Optimizer/Slam2D true "
             "--Icp/PointToPlane true --Icp/MaxCorrespondenceDistance 0.5 "
             "--RGBD/NeighborLinkRefining true --Grid/Sensor 0 --Grid/RangeMax 15 "
             "--Grid/MaxObstacleHeight 1.5 --Rtabmap/DetectionRate 1")

# Preset used for the published results: raytracing_noisefilter.
PRESET_ARGS = ("--Grid/RayTracing true --Grid/NoiseFilteringRadius 0.1 "
               "--Grid/NoiseFilteringMinNeighbors 3")

INSTRUCTIONS = """
================ EVR - step 0: mapping ================
Run folder: {run_dir}
RTAB-Map parameters: {rtabmap_args}

BEFORE driving through the room, check that the simulator is playing and publishing
the lidar point cloud and the odometry.

1) Safety gate, then the keyboard into it, each in ANOTHER terminal (from the repository folder):
     bash gate_nova_carter.sh auto        (simulation: releases itself; or run it without "auto" and release
                                           it by hand: ros2 service call /safety/acknowledge std_srvs/srv/Trigger)
     ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw
   Keep the speed low: about 0.2 m/s and 0.3 rad/s (keys q/z adjust it).
   Drive straight lines and slow turns; avoid spinning in place.

2) RViz, on any ROS 2 Jazzy machine:
     rviz2 -d evr_bringup/rviz/mapping_nova_carter.rviz --ros-args -p use_sim_time:=true
   (the layout file is in the repository: copy it first if RViz runs on another machine)

3) Drive through the room, then press Ctrl+C ONCE in THIS terminal. Wait for the shutdown to finish.
   Result in {run_dir}: map.pgm, map.yaml, rtabmap.db, run_info.json (and tegrastats.csv on a Jetson)
"""


def _default_rmw():
    """The middleware of the calling shell wins. Without one, use rmw_zenoh_cpp only if it is installed
    (the reference Jetson); otherwise leave the system default alone, so that the launch also works
    on a plain Ubuntu with ROS 2 Jazzy."""
    rmw = os.environ.get("RMW_IMPLEMENTATION")
    if rmw:
        return rmw
    try:
        get_package_prefix("rmw_zenoh_cpp")
        return "rmw_zenoh_cpp"
    except PackageNotFoundError:
        return None


def _launch_setup(context, *args, **kwargs):
    out_dir = os.path.expanduser(LaunchConfiguration("out_dir").perform(context))
    run_name = LaunchConfiguration("run_name").perform(context)
    icp_voxel = LaunchConfiguration("icp_voxel").perform(context)
    extra = LaunchConfiguration("extra_args").perform(context).strip()
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    cloud_topic = LaunchConfiguration("cloud_topic").perform(context)
    odom_topic = LaunchConfiguration("odom_topic").perform(context)
    base_frame = LaunchConfiguration("base_frame").perform(context)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = os.path.join(out_dir, f"{run_name}_{stamp}")
    os.makedirs(run_dir, exist_ok=True)
    latest = os.path.join(out_dir, "latest")             # shortcut to the latest run
    try:
        if os.path.islink(latest):
            os.remove(latest)
        os.symlink(run_dir, latest)
    except OSError:
        pass

    # Do not duplicate Icp/VoxelSize if the user already sets it in extra_args.
    voxel = "" if "--Icp/VoxelSize" in extra else f"--Icp/VoxelSize {icp_voxel}"
    rtabmap_args = " ".join(
        s for s in ["--delete_db_on_start", BASE_ARGS, voxel, PRESET_ARGS, extra] if s)
    db_path = os.path.join(run_dir, "rtabmap.db")

    map_keeper = Node(
        package="evr_bringup", executable="map_keeper", name="map_keeper", output="screen",
        emulate_tty=True,
        parameters=[{"out_dir": run_dir, "autosave_s": float(LaunchConfiguration("autosave_s").perform(context)),
                     "run_label": run_name, "odom_topic": odom_topic, "rtabmap_args": rtabmap_args, "database_path": db_path}])

    actions = []
    rmw = _default_rmw()
    if rmw:
        actions.append(SetEnvironmentVariable("RMW_IMPLEMENTATION", rmw))
    actions += [
        LogInfo(msg=INSTRUCTIONS.format(run_dir=run_dir, rtabmap_args=rtabmap_args)),
        map_keeper,
    ]

    tegrastats_cmd = LaunchConfiguration("tegrastats_cmd").perform(context)
    want_load_log = LaunchConfiguration("tegrastats").perform(context).lower() == "true"
    if want_load_log and shutil.which(tegrastats_cmd.split()[-1]) is None:
        actions.append(LogInfo(msg="tegrastats not found (not a Jetson): the load log is skipped. "
                                   "Launch with tegrastats:=false to silence this message."))
        want_load_log = False
    if want_load_log:
        actions.append(Node(
            package="evr_bringup", executable="tegrastats_logger", name="tegrastats_logger",
            output="screen", emulate_tty=True,
            arguments=["--out", run_dir, "--cmd", tegrastats_cmd]))

    rtabmap_launch = os.path.join(get_package_share_directory("rtabmap_launch"), "launch", "rtabmap.launch.py")
    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rtabmap_launch),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "rtabmap_viz": "false",
            "depth": "false",
            "subscribe_scan_cloud": "true",
            "scan_cloud_topic": cloud_topic,
            "odom_topic": odom_topic,
            "visual_odometry": "false",
            "frame_id": base_frame,
            "approx_sync": "true",
            "qos": "2",
            "database_path": db_path,
            "rtabmap_args": rtabmap_args,
        }.items())
    # rtabmap starts 2 s after map_keeper: the subscriber exists before the first map.
    # rtabmap_launch has no argument for tf_tolerance (it stays at 0.1): set it as a ROS parameter
    # for the nodes started inside this group only. Both spellings: undeclared ones are ignored.
    tol = float(LaunchConfiguration("tf_tolerence").perform(context))
    rtabmap_group = GroupAction([SetParameter(name="tf_tolerance", value=tol),
                                 SetParameter(name="tf_tolerence", value=tol), rtabmap])
    actions.append(TimerAction(period=2.0, actions=[rtabmap_group]))

    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[
        LogInfo(msg="Shutdown requested: wait for it to finish (rtabmap.db and map.pgm are being written).")])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("out_dir", default_value="~/evr_runs", description="Root folder of the runs (OUT)"),
        DeclareLaunchArgument("run_name", default_value="mapping", description="Run name (folder prefix)"),
        DeclareLaunchArgument("icp_voxel", default_value="0.05", description="Icp/VoxelSize (m)"),
        DeclareLaunchArgument("extra_args", default_value="", description="Extra RTAB-Map arguments"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("cloud_topic", default_value="/point_cloud", description="Lidar PointCloud2 topic"),
        DeclareLaunchArgument("odom_topic", default_value="/odom", description="Odometry topic"),
        DeclareLaunchArgument("base_frame", default_value="base_link", description="Robot base frame"),
        DeclareLaunchArgument("tf_tolerence", default_value="0.5",
                              description="RTAB-Map map->odom stamp tolerance (s, written like this in rtabmap_launch). "
                                          "Slow simulator (RTF < 1): scans are newer than the last map->odom without it."),
        DeclareLaunchArgument("autosave_s", default_value="30", description="Map autosave period (s, 0 = off)"),
        DeclareLaunchArgument("tegrastats", default_value="true", description="Jetson load log (tegrastats)"),
        DeclareLaunchArgument("tegrastats_cmd", default_value="tegrastats", description='e.g. "sudo tegrastats"'),
        OpaqueFunction(function=_launch_setup),
    ])
