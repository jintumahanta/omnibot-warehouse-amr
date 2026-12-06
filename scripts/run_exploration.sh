#!/usr/bin/env bash
# Autonomous exploration in one command: fresh Gazebo (wheel physics) + SLAM + Nav2 (omni),
# the robot maps the unknown warehouse by itself, drives home, saves and scores the map.
#   bash $(ros2 pkg prefix omni_robot)/share/omni_robot/scripts/run_exploration.sh [time_limit_s]
TIME_LIMIT=${1:-900}
source /opt/ros/jazzy/setup.bash
source ~/omni_ws/install/setup.bash
LOG=~/omni_ws/results/logs/explore_$(date +%Y%m%d_%H%M%S); mkdir -p "$LOG"
PGIDS=()
start() { local n=$1; shift; setsid ros2 "$@" > "$LOG/$n.log" 2>&1 & PGIDS+=($!); echo "  started $n"; }
stop_all() {
  for g in "${PGIDS[@]}"; do kill -INT -- -"$g" 2>/dev/null; done
  for _ in $(seq 1 15); do a=0; for g in "${PGIDS[@]}"; do kill -0 -- -"$g" 2>/dev/null && a=1; done; [ $a -eq 0 ] && break; sleep 1; done
  for g in "${PGIDS[@]}"; do kill -9 -- -"$g" 2>/dev/null; done
  pkill -9 -f "gz sim" 2>/dev/null; pkill -9 -f parameter_bridge 2>/dev/null; PGIDS=()
}
trap 'echo; echo "stopping ..."; stop_all; exit 130' INT TERM
wait_topic() { local t0=$SECONDS; until timeout 5 ros2 topic echo --once "$1" > /dev/null 2>&1; do
  (( SECONDS - t0 > $2 )) && { echo "  !! no $1 - see $LOG"; return 1; }; done; echo "  $1 is up"; }

echo "=== autonomous exploration (time limit ${TIME_LIMIT} s) ==="
start gazebo launch omni_robot gazebo.launch.py drive_mode:=wheels rviz:=false
if wait_topic /odom_gt 120 && wait_topic /odom 60; then
  start slam launch omni_robot slam.launch.py
  sleep 8
  start nav2 launch omni_robot nav2.launch.py mode:=omni
  t0=$SECONDS; until ros2 action list 2>/dev/null | grep -q navigate_to_pose; do
    (( SECONDS - t0 > 120 )) && { echo "  !! Nav2 did not start - see $LOG"; stop_all; exit 1; }; sleep 2; done
  sleep 5
  ros2 run omni_robot explore --time-limit "$TIME_LIMIT" 2>&1 | tee "$LOG/explore.txt"
fi
stop_all
D=$(ls -dt ~/omni_ws/results/exploration_* 2>/dev/null | head -1)
WIN_HOME=$(cmd.exe /c "echo %USERPROFILE%" 2>/dev/null | tr -d '\r')       # ask Windows (WSL interop)
DL=""; [ -n "$WIN_HOME" ] && DL="$(wslpath "$WIN_HOME" 2>/dev/null)/Downloads"
[ -d "$DL" ] || DL="/mnt/c/Users/$USER/Downloads"          # Windows paths ignore letter case
if [ -n "$D" ] && [ -d "$DL" ]; then cp -r "$D" "$DL/" && echo "Copied $(basename "$D") to $DL"
else echo "Could not find your Windows Downloads folder. Results are in: $D"; fi
echo "Send me: map_vs_truth.png, summary.json, progress.csv (from $(basename "${D:-exploration_}") )"
