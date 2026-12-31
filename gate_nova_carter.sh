#!/usr/bin/env bash
# Safety gate for the Nova Carter (config: evr_safety/config/safety_gate_nova_carter.yaml).
#
#   bash gate_nova_carter.sh              manual: the gate starts latched; you acknowledge it yourself
#                                         (ros2 service call /safety/acknowledge std_srvs/srv/Trigger)
#   bash gate_nova_carter.sh auto [s]     SIMULATION ONLY: the gate releases itself after [s] seconds
#                                         (default 3) of healthy inputs, at startup and after each fault
#
# Auto mode removes the human from the restart after a fault. Never use it on a physical robot.
# It does NOT bypass the checks: the acknowledgement is still refused while the lidar, the odometry or the
# TF are not fresh, and while a non-zero command is flowing (the output stays zero, the gate stays latched).
#
# The config path is taken from this script's folder (next to the evr_* packages). ROS 2 and the
# workspace sourced. After a git pull that changed evr_safety, build it once (C++ node, a few minutes on a Jetson):
#   cd ~/ws && colcon build --packages-select evr_safety && source install/setup.bash
#
# What the gate is doing, any time:  ros2 topic echo /safety/status --once
#   (key auto_ack_after_s says "off" or the delay; the event log is in ~/evr_runs/safety/)

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CFG="$HERE/evr_safety/config/safety_gate_nova_carter.yaml"
MODE="${1:-manual}"
DELAY="${2:-3.0}"

if [ "$MODE" != "manual" ] && [ "$MODE" != "auto" ]; then
  echo "Usage: bash gate_nova_carter.sh [manual | auto [seconds]]" >&2
  exit 1
fi
if [ ! -f "$CFG" ]; then
  echo "ERROR: file not found: $CFG" >&2
  exit 1
fi
if ! command -v ros2 > /dev/null 2>&1 || ! ros2 pkg prefix evr_safety > /dev/null 2>&1; then
  echo "ERROR: ros2 or package evr_safety not found. Source ROS 2 and the workspace first:" >&2
  echo "  source /opt/ros/jazzy/setup.bash && source ~/ws/install/setup.bash" >&2
  exit 1
fi

# The gate is a compiled C++ node. An old Python build of evr_safety left in the workspace would be
# picked up silently (a Python entry point is a text file, a C++ one is a binary): refuse it.
GATE_BIN="$(ros2 pkg prefix evr_safety)/lib/evr_safety/safety_gate"
if [ "$(head -c 4 "$GATE_BIN" 2> /dev/null)" != $'\x7fELF' ]; then
  echo "ERROR: the installed evr_safety is not the C++ build (old Python install?). Rebuild it from scratch:" >&2
  echo "  cd ~/ws && rm -rf build/evr_safety install/evr_safety && colcon build --packages-select evr_safety && source install/setup.bash" >&2
  exit 1
fi

ARGS=(--params-file "$CFG")
if [ "$MODE" = "auto" ]; then
  if ! [[ "$DELAY" =~ ^[0-9]+(\.[0-9]+)?$ ]] || ! awk -v d="$DELAY" 'BEGIN { exit !(d > 0) }'; then
    echo "ERROR: the delay must be a number of seconds above 0 (got '$DELAY')." >&2
    exit 1
  fi
  # The delay must be written as a float for ROS (3 -> 3.0).
  case "$DELAY" in *.*) ;; *) DELAY="${DELAY}.0" ;; esac
  ARGS+=(-p "auto_ack_after_s:=$DELAY")
  echo "!!! AUTOMATIC ACKNOWLEDGEMENT, ${DELAY} s -- SIMULATION ONLY. Never on a physical robot. !!!"
else
  echo "Manual mode: acknowledge with  ros2 service call /safety/acknowledge std_srvs/srv/Trigger"
fi
echo "Config: $CFG"
echo

exec ros2 run evr_safety safety_gate --ros-args "${ARGS[@]}"
