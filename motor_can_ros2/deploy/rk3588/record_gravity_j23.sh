#!/usr/bin/env bash
set -e
cd /home/cat/teleop_master_ws
source ./setup_teleop_master.bash
mkdir -p recordings
RUN=$(mktemp -d "$PWD/recordings/master_gravity_j23_$(date +%Y%m%d_%H%M%S)_XXXXXX")
echo "录包目录  $RUN"
cp "$(ros2 pkg prefix --share motor_can_ros2)/config/motor_config.yaml" "$RUN/"
ip -details -statistics link show can0 > "$RUN/can_before.txt"
grep 'can state' "$RUN/can_before.txt" || true
candump -L -d 'can0,0:0,#1FFFFFFF' > "$RUN/can0.log" 2> "$RUN/candump.stderr" &
CAN_PID=$!
finish_capture() {
  kill "$CAN_PID" 2>/dev/null || true
  wait "$CAN_PID" 2>/dev/null || true
  ip -details -statistics link show can0 > "$RUN/can_after.txt" || true
  echo "录包目录  $RUN"
}
trap finish_capture EXIT
sleep 0.3
kill -0 "$CAN_PID" || { cat "$RUN/candump.stderr"; exit 1; }
ros2 bag record -s sqlite3 -o "$RUN/bag" /teleop/master_enable /master/joint_states /master_position_controller/commands /rosout
