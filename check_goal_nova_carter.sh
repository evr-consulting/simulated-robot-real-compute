#!/usr/bin/env bash
# Goal test with the Nova Carter: which result code does Nav2 return, with a TF error (102) or not?
#
# Why: a goal can end after about 2 s with error_code 102 (TF_ERROR of the controller) although the plan
# was computed. This script tells that failure from the others. 102 = a transform problem. 105 = the
# controller ran without a TF error and only stopped because the robot did not move
# (FAILED_TO_MAKE_PROGRESS, about 20 s of simulated time).
#
# NOT read-only: it sends ONE navigation goal straight ahead of the robot (frame base_link, +x) and, at the
# end, cancels all goals of /navigate_to_pose. The robot moves only if the safety gate is running AND
# acknowledged (this script never acknowledges it: that is a human action, see SAFETY.md).
# Without the gate nothing reaches /cmd_vel: expect 105, and that is still a useful answer.
#
# WARNING: with no /scan the local costmap is blind. Nav2 does not see obstacles, and the gate does not
# check geometry (the cloud is used only for staleness). Keep the path in front of the robot clear.
# The distance is limited to 3 m for that reason.
#
# Usage (Jetson, ROS 2 and workspace sourced, navigation.launch.py running, simulator playing):
#   bash check_goal_nova_carter.sh [distance_m]        (default 1.5)
# Output: printed and saved in ros2_goal_nova_carter_checks_<date>.txt in the current directory
#         (keep that file as the evidence of the test).
#
# Each command stops after its timeout (SIGINT, then SIGKILL 5 s later), so the script never hangs.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DIST="${1:-1.5}"
if ! [[ "$DIST" =~ ^[0-9]+(\.[0-9]+)?$ ]] || ! awk -v d="$DIST" 'BEGIN { exit !(d > 0 && d <= 3.0) }'; then
  echo "ERROR: distance must be a number in ]0, 3] metres (got '$DIST')." >&2
  exit 1
fi
if ! command -v ros2 > /dev/null 2>&1; then
  echo "ERROR: ros2 not found. Source ROS 2 and the workspace first." >&2
  exit 1
fi

OUT="ros2_goal_nova_carter_checks_$(date +%Y-%m-%d_%H.%M.%S).txt"
TMP_CMD="$(mktemp)"
TMP_GOAL="$(mktemp)"
trap 'rm -f "$TMP_CMD" "$TMP_GOAL"' EXIT

# The ros2 tools are Python: without this, their output is buffered when piped to tee and lost if killed.
export PYTHONUNBUFFERED=1

# tf2_echo is called directly when it can be found ("ros2 run" can leave it running if it hangs at shutdown).
TF2_ECHO="$(ros2 pkg prefix tf2_ros 2>/dev/null)/lib/tf2_ros/tf2_echo"
[ -x "$TF2_ECHO" ] || TF2_ECHO="ros2 run tf2_ros tf2_echo"
SIMTIME=(--ros-args -p use_sim_time:=true)

# run <timeout in seconds> <command...>
run() {
  local t="$1"; shift
  echo
  echo "\$ $*"
  timeout -s INT -k 5 "$t" "$@" 2>&1
}

{
  echo "Goal test of $(date -Iseconds) on $(hostname): ${DIST} m straight ahead (base_link +x)"

  echo
  echo "### 1. Who commands the robot? Nav2 publishes on /cmd_vel_raw, the robot listens on /cmd_vel."
  echo "### Expected with the gate: node 'safety_gate' is subscribed to /cmd_vel_raw and publishes /cmd_vel."
  run 10 ros2 topic info /cmd_vel_raw -v
  run 10 ros2 topic info /cmd_vel -v | tee "$TMP_CMD"
  if grep -q "safety_gate" "$TMP_CMD"; then
    echo
    echo ">>> GATE: a safety_gate node is present on /cmd_vel."
  else
    echo
    echo ">>> GATE: NOT running (no safety_gate on /cmd_vel). The robot will not move: expect 105 below."
    echo ">>> To start it (other terminal, then acknowledge it with a zero command):"
    echo ">>>   ros2 launch evr_safety safety_gate.launch.py config:=${HERE}/evr_safety/config/safety_gate_nova_carter.yaml"
    echo ">>>   ros2 service call /safety/acknowledge std_srvs/srv/Trigger"
  fi

  echo
  echo "### 2. Gate state (published once per change; the line 'latched' says if the stop is still locked)"
  run 6 ros2 topic echo /safety/status --once

  echo
  echo "### 3. Nav2 action server"
  run 10 ros2 action info /navigate_to_pose

  echo
  echo "### 4. Simulator clock. Real rate of /clock and the simulated step between two messages."
  echo "### Real-time factor (RTF) is about: rate in Hz x step in seconds (step = difference of nanosec values)."
  echo "### The gate timeouts are in REAL seconds: Nav2 must publish at least every 0.5 s real."
  run 8 ros2 topic hz /clock
  run 3 ros2 topic echo /clock --field clock.nanosec | head -24

  echo
  echo "### 5. Robot pose in map BEFORE the goal. Expected: a transform (map -> base_link resolved)."
  echo "### 'not part of the same tree' means a frame with two parents, or a missing use_sim_time."
  run 6 $TF2_ECHO map base_link "${SIMTIME[@]}"

  echo
  echo "### 6. Is 'world' still a parent of odom? Expected: only 'Waiting for transform', never a transform."
  echo "### A transform here = double parent of odom (some robot models still publish world -> odom)."
  run 5 $TF2_ECHO world odom "${SIMTIME[@]}"

  echo
  echo "### 7. THE GOAL: ${DIST} m ahead. Result code 102 = TF_ERROR, 105 = no progress, 0 = reached."
  echo "# (waits for the result, 120 s real time at most)"
  run 120 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: base_link}, pose: {position: {x: ${DIST}, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" \
    | tee "$TMP_GOAL"

  echo
  echo "### 8. Cancel all goals (so nothing keeps driving after this script)"
  run 10 ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"

  echo
  echo "### 9. Robot pose in map AFTER the goal (compare with step 5: did it move?)"
  run 6 $TF2_ECHO map base_link "${SIMTIME[@]}"

  echo
  echo "### SUMMARY"
  CODE="$(grep -E "error_code:" "$TMP_GOAL" | tail -1 | sed 's/.*error_code: *//')"
  STATUS="$(grep -E "Goal finished with status" "$TMP_GOAL" | tail -1)"
  if grep -q "Goal accepted" "$TMP_GOAL"; then ACCEPTED="accepted"; else ACCEPTED="NOT accepted"; fi
  echo "goal: ${ACCEPTED}; ${STATUS:-no final status (timeout or interrupted)}; error_code: ${CODE:-none}"
  case "$CODE" in
    0)   echo "0   = no error: goal reached." ;;
    100) echo "100 = UNKNOWN (controller)." ;;
    101) echo "101 = INVALID_CONTROLLER." ;;
    102) echo "102 = TF_ERROR: a transform the controller needs could not be resolved (see steps 5 and 6 above)." ;;
    103) echo "103 = INVALID_PATH." ;;
    104) echo "104 = PATIENCE_EXCEEDED." ;;
    105) echo "105 = FAILED_TO_MAKE_PROGRESS: no TF error in the controller; the robot did not move 0.5 m in 20 s simulated (normal without the gate)." ;;
    106) echo "106 = NO_VALID_CONTROL." ;;
    107) echo "107 = CONTROLLER_TIMED_OUT." ;;
    "")  echo "No error code printed: see step 7 above." ;;
    *)   echo "Other code (not decoded here): see the nav2_msgs action definitions (planner codes, BT codes)." ;;
  esac
} 2>&1 | tee "$OUT"

echo
echo "Saved in: $OUT"
