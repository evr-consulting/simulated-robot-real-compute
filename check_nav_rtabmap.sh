#!/usr/bin/env bash
# Read-only diagnosis for "no map frame / no map -> odom when navigation.launch.py runs".
# Run it on the Jetson WHILE the navigation launch is running (and the simulator is playing).
#
# It only subscribes and prints, it publishes nothing.
#
# Usage:   bash check_nav_rtabmap.sh [cloud_topic] [odom_topic]
# Default: Nova Carter topic names (see docs/00_robot_and_sensors.md)
# Output:  printed and saved in ros2_nav_rtabmap_checks_<date>.txt in the current directory
#          (keep that file as the evidence of the check).
#
# Each command stops after its timeout (SIGINT, then SIGKILL 5 s later), so the script never hangs.
# An empty result after a command means nothing was received within the timeout.

CLOUD="${1:-/front_3d_lidar/lidar_points}"
ODOM="${2:-/chassis/odom}"
OUT="ros2_nav_rtabmap_checks_$(date +%Y-%m-%d_%H.%M.%S).txt"

# The ros2 tools are Python: without this, their output is buffered when piped to tee and lost if killed.
export PYTHONUNBUFFERED=1

# run <timeout in seconds> <command...>
run() {
  local t="$1"; shift
  echo
  echo "\$ $*"
  timeout -s INT -k 5 "$t" "$@" 2>&1
}

{
  echo "Checks of $(date -Iseconds) on $(hostname)"
  echo "cloud=$CLOUD odom=$ODOM"

  echo
  echo "### 1. Who is subscribed to the cloud and to the odometry? Expected: /rtabmap/rtabmap on both."
  echo "# Look at 'Node name' under 'Subscription count', and at the QoS of each subscriber."
  run 15 ros2 topic info "$CLOUD" -v
  run 15 ros2 topic info "$ODOM" -v

  echo
  echo "### 2. Default topics. Expected: no subscriber. A subscriber here means a launch started without"
  echo "### cloud_topic / odom_topic (RTAB-Map listening to topics that do not exist for this robot)."
  run 15 ros2 topic info /point_cloud
  run 15 ros2 topic info /odom

  echo
  echo "### 3. RTAB-Map topics and nodes"
  run 15 bash -c "ros2 topic list | grep -i -E 'rtabmap|local_costmap|global_costmap'"
  run 15 bash -c "ros2 node list | grep -i -E 'rtabmap|controller|planner|bt_navigator|lifecycle'"

  echo
  echo "### 4. Is RTAB-Map processing data? Messages here mean yes (a localization pose per processed frame)."
  run 15 ros2 topic hz /rtabmap/localization_pose

  echo
  echo "### 5. Is map -> odom published? (the transform, or 'Waiting for transform' repeated)"
  # tf2_echo is called directly when it can be found ("ros2 run" can leave it running if it hangs at shutdown).
  TF2_ECHO="$(ros2 pkg prefix tf2_ros 2>/dev/null)/lib/tf2_ros/tf2_echo"
  [ -x "$TF2_ECHO" ] || TF2_ECHO="ros2 run tf2_ros tf2_echo"
  run 8 $TF2_ECHO map odom

  echo
  echo "### 6. What RTAB-Map said at startup and since (newest launch log that contains RTAB-Map output)"
  # Newest launch.log that contains RTAB-Map output. (Never call grep without a file here: it would wait on the keyboard.)
  LOGF=""
  for f in $(ls -t "$HOME"/.ros/log/*/launch.log 2>/dev/null); do
    if grep -q 'rtabmap.rtabmap' "$f" < /dev/null; then LOGF="$f"; break; fi
  done
  if [ -n "$LOGF" ]; then
    echo "# log file: $LOGF ($(wc -l < "$LOGF") lines)"
    echo "# --- topics RTAB-Map subscribed to:"
    grep -i -A4 "subscribed to" "$LOGF" | head -20
    echo "# --- last warnings and errors from rtabmap:"
    grep -i -E "warn|error|did not receive|could not|transform" "$LOGF" | grep -i rtabmap | tail -30
  else
    echo "# No launch log with RTAB-Map output found in ~/.ros/log."
    echo "# Restart the navigation with:  ros2 launch ... 2>&1 | tee ~/nav_run.log   then run:"
    echo "#   grep -iE 'warn|error|did not receive|could not|transform' ~/nav_run.log | grep -i rtabmap | tail -30"
  fi
} 2>&1 | tee "$OUT"

echo
echo "Saved in $OUT"
