#!/usr/bin/env bash
# One command for the whole physics experiment (drive_mode:=wheels):
#   1. drive test        - checks the wheel physics, odometry and EKF on simple moves
#   2. omni missions     - fresh simulation: Gazebo + SLAM + Nav2 (mode:=omni), N rounds of deliveries
#   3. locked missions   - fresh simulation, Nav2 mode:=locked (no sideways motion), N rounds
#   4. summary           - results table with spread and 95 % confidence intervals
#
# Usage (in Ubuntu / WSL, after colcon build):
#   bash ~/omni_ws/src/<package folder>/scripts/run_experiment.sh            # 3 rounds per mode (12 trips each)
#   bash .../run_experiment.sh 2 2                                            # fewer rounds
#   bash .../run_experiment.sh 3 3 skip-test                                   # skip the drive test
# Ctrl+C stops everything cleanly. Logs: ~/omni_ws/results/logs/<time>/

ROUNDS_OMNI=${1:-3}
ROUNDS_LOCKED=${2:-3}
SKIP_TEST=${3:-}

source /opt/ros/jazzy/setup.bash
source ~/omni_ws/install/setup.bash

LOG=~/omni_ws/results/logs/$(date +%Y%m%d_%H%M%S)
mkdir -p "$LOG"
PGIDS=()

say() { echo -e "\n\033[1;36m=== $* ===\033[0m"; }

start() {                      # start <logname> <ros2 args...>  (own process group, logged)
  local name=$1; shift
  setsid ros2 "$@" > "$LOG/$name.log" 2>&1 &
  PGIDS+=($!)
  echo "  started $name (log: $LOG/$name.log)"
}

stop_all() {
  for g in "${PGIDS[@]}"; do kill -INT -- -"$g" 2>/dev/null; done
  for _ in $(seq 1 15); do
    alive=0
    for g in "${PGIDS[@]}"; do kill -0 -- -"$g" 2>/dev/null && alive=1; done
    [ $alive -eq 0 ] && break
    sleep 1
  done
  for g in "${PGIDS[@]}"; do kill -9 -- -"$g" 2>/dev/null; done
  pkill -9 -f "gz sim" 2>/dev/null
  pkill -9 -f parameter_bridge 2>/dev/null
  PGIDS=()
  sleep 3
}
trap 'echo; echo "stopping ..."; stop_all; exit 130' INT TERM

wait_topic() {                 # wait_topic <topic> <timeout s>
  local t0=$SECONDS
  until timeout 5 ros2 topic echo --once "$1" > /dev/null 2>&1; do
    if (( SECONDS - t0 > $2 )); then echo "  !! no data on $1 after $2 s - see $LOG"; return 1; fi
  done
  echo "  $1 is up ($(( SECONDS - t0 )) s)"
}

wait_action() {                # wait_action <name> <timeout s>
  local t0=$SECONDS
  until ros2 action list 2>/dev/null | grep -q "$1"; do
    if (( SECONDS - t0 > $2 )); then echo "  !! $1 not available after $2 s - see $LOG"; return 1; fi
    sleep 2
  done
  echo "  $1 is up ($(( SECONDS - t0 )) s)"
}

start_sim() {
  start "gazebo_$1" launch omni_robot gazebo.launch.py drive_mode:=wheels rviz:=false
  wait_topic /odom_gt 120 && wait_topic /odom 60
}

# ---------------------------------------------------------------- 1. drive test
if [ "$SKIP_TEST" != "skip-test" ]; then
  say "1/4 drive test (wheel physics, odometry, EKF)"
  TEST_OK=1
  if start_sim test; then
    gz sdf -p /tmp/omni_robot.urdf > "$LOG/robot.sdf" 2>&1    # the robot exactly as Gazebo got it
    ros2 run omni_robot drive_test 2>&1 | tee "$LOG/drive_test.txt"
    [ "${PIPESTATUS[0]}" -eq 0 ] || TEST_OK=0
  else
    TEST_OK=0
  fi
  stop_all
  if [ $TEST_OK -eq 0 ]; then
    echo
    echo "The drive test did not pass, so the missions were not started (they would only fail)."
    cp "$LOG/drive_test.txt" "$LOG/gazebo_test.log" "$LOG/robot.sdf" ~/omni_ws/results/ 2>/dev/null
    echo "Send me these 3 files from ~/omni_ws/results: drive_test.txt, gazebo_test.log, robot.sdf"
    exit 1
  fi
fi

# ---------------------------------------------------------------- 2 + 3. missions
for MODE in omni locked; do
  if [ "$MODE" = omni ]; then ROUNDS=$ROUNDS_OMNI; STEP=2; else ROUNDS=$ROUNDS_LOCKED; STEP=3; fi
  say "$STEP/4 $MODE missions: $ROUNDS rounds = $((ROUNDS * 4)) trips"
  if start_sim "$MODE"; then
    start "slam_$MODE" launch omni_robot slam.launch.py
    sleep 8
    start "nav2_$MODE" launch omni_robot nav2.launch.py mode:="$MODE"
    if wait_action navigate_to_pose 120; then
      sleep 5
      ros2 run omni_robot mission deliver --rounds "$ROUNDS" --mode "$MODE" 2>&1 | tee "$LOG/mission_$MODE.txt"
    fi
  fi
  stop_all
done

# ---------------------------------------------------------------- 4. summary
say "4/4 summary"
SUMMARY=$(ros2 pkg prefix omni_robot)/share/omni_robot/scripts/summarize_results.py
python3 "$SUMMARY" ~/omni_ws/results/missions_v2.csv | tee "$LOG/summary.txt"
echo
echo "Done. Send me these files:"
echo "  ~/omni_ws/results/drive_test.csv"
echo "  ~/omni_ws/results/missions_v2.csv"
echo "  ~/omni_ws/results/summary_v2.md"
echo "Logs: $LOG"
