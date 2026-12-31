#!/usr/bin/env bash
# Navigation (RTAB-Map localization + Nav2) with the Isaac Sim Nova Carter.
# Same command as in docs/03_navigate.md, with the Nova Carter arguments filled in.
#
# Why the three robot arguments are needed:
#   without cloud_topic / odom_topic / base_frame, RTAB-Map keeps its default topics (/point_cloud, /odom),
#   receives nothing, and never publishes the map frame nor the map -> odom transform.
#
# Usage (on the Jetson, in a terminal where ROS 2 and the workspace are already sourced):
#   cd <folder of this script> && bash nav_nova_carter.sh [path/to/rtabmap.db]
#
# Default database: ~/evr_runs/latest/rtabmap.db  (the shortcut to the latest mapping run)
# Config files are taken from this script's folder (next to the evr_* packages).
# On a Jetson it also logs the load in ~/evr_runs/navigation_<date>/tegrastats.csv (the shortcut latest is not touched).
#
# After 20-30 s (database load, then the initial pose is sent after 10 s), in another terminal:
#   ros2 run tf2_ros tf2_echo map odom
#   or: bash check_nav_rtabmap.sh      (from this same folder)
# /rtabmap/rtabmap must then appear among the subscribers of /front_3d_lidar/lidar_points.
#
# initial_pose.yaml says: map frame, x 0, y 0, yaw 0. The Nova Carter must start
# from the same point as when the map was recorded, otherwise the map is shifted.
# This script only launches; it does not build, publish anything else, or touch the database.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DB="${1:-$HOME/evr_runs/latest/rtabmap.db}"
PARAMS="$HERE/evr_navigation/config/nav2_nova_carter.yaml"
INITIAL_POSE="$HERE/evr_navigation/config/initial_pose.yaml"

CLOUD="/front_3d_lidar/lidar_points"
ODOM="/chassis/odom"
BASE_FRAME="base_link"

# Refuse to start on a missing file, with the name of the file.
for f in "$DB" "$PARAMS" "$INITIAL_POSE"; do
  if [ ! -f "$f" ]; then
    echo "ERROR: file not found: $f" >&2
    exit 1
  fi
done

# The workspace must be sourced (this script does not guess your RMW settings).
if ! command -v ros2 > /dev/null 2>&1 || ! ros2 pkg prefix evr_navigation > /dev/null 2>&1; then
  echo "ERROR: ros2 or package evr_navigation not found. Source ROS 2 and the workspace first:" >&2
  echo "  source /opt/ros/jazzy/setup.bash && source ~/ws/install/setup.bash" >&2
  exit 1
fi

echo "Database     : $DB"
echo "Nav2 params  : $PARAMS"
echo "Initial pose : $INITIAL_POSE"
echo "Cloud / odom / base frame : $CLOUD  $ODOM  $BASE_FRAME"
echo

exec ros2 launch evr_navigation navigation.launch.py \
  database_path:="$DB" \
  cloud_topic:="$CLOUD" \
  odom_topic:="$ODOM" \
  base_frame:="$BASE_FRAME" \
  params_file:="$PARAMS" \
  initial_pose_file:="$INITIAL_POSE"
