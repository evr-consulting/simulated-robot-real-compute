#!/usr/bin/env bash
# Makes a 2D /scan from the Nova Carter 3D lidar cloud, so that the Nav2 costmaps get obstacles.
# The scene publishes no 2D scan, and Nav2 (nav2_nova_carter.yaml) reads /scan: without this node the local
# costmap stays empty and the robot is blind to obstacles.
#
# Usage (Jetson, ROS 2 and workspace sourced, simulator playing), in its own terminal, next to navigation:
#   bash scan_nova_carter.sh [cloud_topic]      (default /front_3d_lidar/lidar_points)
# Stop with Ctrl+C. Check from another terminal:   ros2 topic hz /scan
# (the node processes nothing while nobody subscribes to /scan: Nav2 and RViz are subscribers)
#
# Needs the package: sudo apt install ros-jazzy-pointcloud-to-laserscan   (check: apt-cache policy ros-jazzy-pointcloud-to-laserscan)
#
# Values (explained in docs/03_navigate.md):
#   - no target_frame: the scan is made in the frame of the cloud (front_3d_lidar); heights are relative to the lidar.
#   - the lidar is 0.526 m above base_link (measured): a floor is at least 0.526 m below it, so the slice
#     [-0.30, +0.10] m around the lidar rejects the floor. Obstacles lower than about 0.23 m are NOT seen.
#   - full 360 degrees (the ROS 2 package defaults are -pi..+pi as well, set explicitly here anyway).
#   - range_max 12 m: Nav2 uses 5 to 6 m; this only limits what RViz draws.
#   - range_min 0.45 m: first value; if the robot's own body shows in the scan in RViz, raise it.

CLOUD="${1:-/front_3d_lidar/lidar_points}"

if ! command -v ros2 > /dev/null 2>&1; then
  echo "ERROR: ros2 not found. Source ROS 2 and the workspace first." >&2
  exit 1
fi

# The executable name is checked, not assumed.
EXES="$(ros2 pkg executables pointcloud_to_laserscan 2> /dev/null)"
if ! grep -q "pointcloud_to_laserscan_node" <<< "$EXES"; then
  echo "ERROR: pointcloud_to_laserscan_node not found (package missing or other executable name)." >&2
  echo "  Executables found: ${EXES:-none}" >&2
  echo "  Install with: sudo apt install ros-jazzy-pointcloud-to-laserscan" >&2
  exit 1
fi

echo "Cloud in : $CLOUD"
echo "Scan out : /scan (frame of the cloud)"
echo

exec ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
  -r __node:=scan_from_cloud \
  -r cloud_in:="$CLOUD" -r scan:=/scan \
  -p use_sim_time:=true \
  -p min_height:=-0.30 -p max_height:=0.10 \
  -p angle_min:=-3.14159 -p angle_max:=3.14159 -p angle_increment:=0.0087 \
  -p scan_time:=0.17 \
  -p range_min:=0.45 -p range_max:=12.0 -p use_inf:=true
