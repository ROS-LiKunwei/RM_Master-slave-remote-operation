#!/usr/bin/env bash
# 在地面端已启动的驱动旁被动记录。第一个参数为 train 或 validation。
set -e
case "${1:-}" in train|validation) ;; *) echo "usage: bash $0 train|validation"; exit 2;; esac
command -v candump >/dev/null
ip -o link show can0 | grep -q "state UP" || { echo "can0 未启动，未开始采集" >&2; exit 1; }
share="$(ros2 pkg prefix --share motor_can_ros2)"
root="${GRAVITY_RECORD_ROOT:-$PWD/recordings}"
mkdir -p "$root"
run="$(mktemp -d "$root/gravity_${1}_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
echo "$run"
cp "$share/config/motor_config.yaml" "$run/"
cp "$(ros2 pkg prefix --share rm_ground_master_description)/urdf/ground_master.urdf" "$run/"
ros2 param dump --no-daemon /motor_can_node > "$run/runtime.yaml"
grep -q "gravity_model_joint_offsets_rad:" "$run/runtime.yaml" || { echo "未读到驱动参数" >&2; exit 1; }
ip -details -statistics link show can0 > "$run/before.txt"
trap 'ip -details -statistics link show can0 > "$run/after.txt"; echo "$run"' EXIT
candump -L -d 'can0,0:0,#1FFFFFFF' > "$run/can0.log" 2> "$run/candump.stderr"
