#!/usr/bin/env bash
# Patrol: a SQUARE to the right of the robot, in the `map` frame, back to the start, then again.
#
#   bash waypoints_nova_carter.sh [loops]        (default 3, 0 = until Ctrl+C)
#   SIDE=2 bash waypoints_nova_carter.sh                               smaller square (side in metres, default 3)
#
# Needs: simulator playing, navigation running (nav_nova_carter.sh), safety gate already acknowledged.
# It does not check or touch the gate. If the robot does not move you get error_code 105 on a leg.
# One goal at a time with `ros2 action send_goal` (same command as check_goal_nova_carter.sh).
# Ctrl+C cancels the current goal and stops. The output is also saved in ros2_waypoints_nova_carter_<date>.txt.
#
# START THE SIMULATION FRESH: the robot is then at the map origin, facing +x (initial_pose.yaml: 0 0 0).
# In ROS the right of the robot is -y. With S = SIDE, the 4 waypoints are the corners of a square, counter-clockwise:
#   1. (0, -S)   S metres to the right
#   2. ( S, -S)  then S metres straight ahead
#   3. ( S,  0)  then S metres to the left, back in line with the start
#   4. ( 0,  0)  then S metres back to the start, facing as at the beginning
# Each waypoint faces the next one (yaw = direction of the next leg), so the robot turns on the spot at the corners.
# The whole square must be inside the MAPPED area and free of obstacles: a waypoint outside the map or in an obstacle
# gives a planner error (2xx). If the robot is NOT at the origin, edit the formula below. RViz "Publish Point"
# (key p) + `ros2 topic echo /clicked_point --once` gives coordinates.
SIDE="${SIDE:-3.0}"
if ! [[ "$SIDE" =~ ^[0-9]+(\.[0-9]+)?$ ]] || ! awk -v s="$SIDE" 'BEGIN { exit !(s > 0 && s <= 6) }'; then
  echo "ERROR: SIDE must be a number in ]0, 6] metres (got '$SIDE')." >&2
  exit 1
fi
# Format of each line: "x y yaw_deg"
mapfile -t WAYPOINTS < <(awk -v s="$SIDE" 'BEGIN { printf "0.0 %.2f 0\n%.2f %.2f 90\n%.2f 0.0 180\n0.0 0.0 0\n", -s, s, -s, s }')
LEG_TIMEOUT="${LEG_TIMEOUT:-90}"     # real seconds allowed per waypoint

LOOPS="${1:-3}"
if ! [[ "$LOOPS" =~ ^[0-9]+$ ]]; then
  echo "Usage: bash waypoints_nova_carter.sh [loops]   (a whole number, 0 = until Ctrl+C)" >&2
  exit 1
fi
if ! command -v ros2 > /dev/null 2>&1; then
  echo "ERROR: ros2 not found. Source ROS 2 and the workspace first." >&2
  exit 1
fi

LOG="ros2_waypoints_nova_carter_$(date +%Y-%m-%d_%H.%M.%S).txt"
exec > >(tee -i "$LOG") 2>&1
echo "Log: $LOG"

export PYTHONUNBUFFERED=1
TMP="$(mktemp)"
trap 'rm -f "$TMP"' EXIT
STOP=0
trap 'STOP=1' INT

cancel_all() {
  timeout -s INT -k 5 10 ros2 service call /navigate_to_pose/_action/cancel_goal \
    action_msgs/srv/CancelGoal "{}" > /dev/null 2>&1
}

explain() {   # error_code -> short hint
  case "$1" in
    0)   echo "" ;;
    102) echo "TF error in the controller" ;;
    104) echo "controller patience exceeded" ;;
    105) echo "robot did not move: is the safety gate acknowledged and the simulator playing?" ;;
    106) echo "no valid control" ;;
    107) echo "controller timed out" ;;
    2??) echo "planner error (goal in an obstacle or no path)" ;;
    *)   echo "see the nav2_msgs action definitions" ;;
  esac
}

OK=0; TOTAL=0; FAILED_LIST=""
LOOP=0
while [ "$LOOPS" -eq 0 ] || [ "$LOOP" -lt "$LOOPS" ]; do
  LOOP=$((LOOP + 1))
  [ "$LOOPS" -eq 0 ] && LABEL="$LOOP" || LABEL="$LOOP/$LOOPS"
  echo "=== loop $LABEL ==="
  N=0
  for WP in "${WAYPOINTS[@]}"; do
    N=$((N + 1))
    read -r X Y YAW <<< "$WP"
    read -r QZ QW <<< "$(awk -v y="$YAW" 'BEGIN { pi = atan2(0, -1); printf "%.6f %.6f", sin(y * pi / 360), cos(y * pi / 360) }')"
    echo "--- waypoint $N: map ($X, $Y), ${YAW} deg"
    : > "$TMP"
    T0=$SECONDS
    timeout --foreground -s INT -k 5 "$LEG_TIMEOUT" ros2 action send_goal /navigate_to_pose \
      nav2_msgs/action/NavigateToPose \
      "{pose: {header: {frame_id: map}, pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: $QZ, w: $QW}}}}" \
      2>&1 | tee -i "$TMP"
    DT=$((SECONDS - T0))
    [ "$STOP" -eq 1 ] && break 2
    STATUS="$(grep -E "Goal finished with status" "$TMP" | tail -1 | sed 's/.*status: *//')"
    CODE="$(grep -E "error_code:" "$TMP" | tail -1 | sed 's/.*error_code: *//')"
    TOTAL=$((TOTAL + 1))
    if [ "$STATUS" = "SUCCEEDED" ]; then
      OK=$((OK + 1))
      echo ">>> [$LABEL] waypoint $N: SUCCEEDED in ${DT} s"
    else
      if [ -z "$STATUS" ]; then
        STATUS="no result"
        grep -q "Goal accepted" "$TMP" || STATUS="goal not accepted (Nav2 not running?)"
        cancel_all      # timeout: make sure nothing keeps driving
      fi
      HINT=""
      [ -n "$CODE" ] && HINT="$(explain "$CODE")"
      echo ">>> [$LABEL] waypoint $N: $STATUS after ${DT} s, error_code ${CODE:-none}${HINT:+ ($HINT)}"
      FAILED_LIST="${FAILED_LIST}  loop $LABEL waypoint $N: $STATUS, error_code ${CODE:-none}"$'\n'
    fi
    sleep 1
    [ "$STOP" -eq 1 ] && break 2
  done
done

if [ "$STOP" -eq 1 ]; then
  echo
  echo "Ctrl+C: cancelling the current goal."
  cancel_all
fi
echo
echo "=== SUMMARY: $OK/$TOTAL waypoints reached ==="
[ -n "$FAILED_LIST" ] && printf "Failed:\n%s" "$FAILED_LIST"
sleep 0.3   # let the log writer flush before the prompt comes back
[ "$STOP" -eq 1 ] && exit 130
[ "$OK" -eq "$TOTAL" ] && exit 0
exit 1
