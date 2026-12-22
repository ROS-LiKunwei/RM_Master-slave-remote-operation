#!/usr/bin/env bash
set -eo pipefail

if [[ $# -lt 2 ]]; then
  printf 'Usage: %s <isolated-install-dir> <result-dir> [--gui] [retreat|approach|wall|wall_15_8 ...]\n' "$0" >&2
  exit 2
fi
install_dir="$(realpath "$1")"
mkdir -p "$2"
run_dir="$(realpath "$2")"
shift 2
gui=false
if [[ "${1:-}" == --gui ]]; then gui=true; shift; fi
cases=("$@")
if [[ ${#cases[@]} == 0 ]]; then cases=(retreat approach wall); fi

source "$install_dir/local_setup.bash"
export ROS_LOCALHOST_ONLY=1
description="$(ros2 pkg prefix --share rm_description)"
model_config="$(ros2 pkg prefix --share rm_63_config)"
teleop="$(ros2 pkg prefix rm_master_slave_teleop)"
test "$teleop" = "$install_dir/rm_master_slave_teleop"
xacro "$description/urdf/rml_63.urdf.xacro" base_type:=base_link_III link6_type:=Link6_6fb > "$run_dir/rml63.urdf"
{
  printf 'rm_teleop_bridge:\n  ros__parameters:\n    output_mode: canfd_stream\n    allow_hardware_output: true\n'
  printf '    robot_description: |\n'
  sed 's/^/      /' "$run_dir/rml63.urdf"
  printf '    robot_description_semantic: |\n'
  sed 's/^/      /' "$model_config/config/rml_63_description.srdf"
} > "$run_dir/model.yaml"
cp "$teleop/share/rm_master_slave_teleop/config/rml63_iii_admittance.yaml" "$run_dir/admittance.yaml"

bridge_pid=
stop_bridge() {
  if [[ -n "$bridge_pid" ]]; then
    kill -TERM "$bridge_pid" 2>/dev/null || true
    wait "$bridge_pid" || true
    bridge_pid=
  fi
}
trap stop_bridge EXIT
for scenario in "${cases[@]}"; do
  case "$scenario" in
    retreat) export ROS_DOMAIN_ID=196 ;;
    approach) export ROS_DOMAIN_ID=197 ;;
    wall|wall_15_8) export ROS_DOMAIN_ID=198 ;;
    *) exit 2 ;;
  esac
  if [[ -n "$(ros2 node list --no-daemon)" ]]; then
    printf 'ROS domain %s already has a running node.\n' "$ROS_DOMAIN_ID" >&2
    exit 2
  fi
  admittance_config="$run_dir/admittance.yaml"
  if [[ "$scenario" == wall_15_8 ]]; then
    admittance_config="$run_dir/admittance_15_8.yaml"
    cp "$run_dir/admittance.yaml" "$admittance_config"
    cat >> "$admittance_config" <<'YAML'
    canfd_contact_admittance_release_n: 8.0
    canfd_contact_admittance_desired_force_n: 8.0
YAML
  fi
  "$teleop/lib/rm_master_slave_teleop/rm_teleop_bridge" --ros-args \
    --params-file "$teleop/share/rm_master_slave_teleop/config/rm65_teleop.yaml" \
    --params-file "$teleop/share/rm_master_slave_teleop/config/rml63_iii_6fb_teleop.yaml" \
    --params-file "$run_dir/model.yaml" --params-file "$admittance_config" \
    > "$run_dir/$scenario-bridge.log" 2>&1 &
  bridge_pid=$!
  command=(ros2 run rm_contact_admittance rml63_mujoco_contact_sim \
    "$run_dir/rml63.urdf" "$scenario" "$run_dir/$scenario.csv")
  if $gui; then
    RM_MUJOCO_VIEWER_DESCRIPTION="$description" "${command[@]}" | tee "$run_dir/$scenario-result.txt"
  else
    timeout 35s "${command[@]}" | tee "$run_dir/$scenario-result.txt"
  fi
  stop_bridge
  if [[ "$scenario" == wall || "$scenario" == wall_15_8 ]]; then
    test "$(rg -c 'contact retreat started \(admittance\)' "$run_dir/$scenario-bridge.log")" -ge 2
    test "$(rg -c 'admittance ended; Ruckig tracking resumed' "$run_dir/$scenario-bridge.log")" -ge 2
  fi
done
