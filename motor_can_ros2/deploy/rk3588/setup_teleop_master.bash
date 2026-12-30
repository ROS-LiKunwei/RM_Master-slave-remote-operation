# Source this file in Bash to use the master teleoperation workspace.
source /opt/ros/humble/setup.bash
_teleop_master_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
_teleop_master_deps="$_teleop_master_root/.deps/opt/ros/humble"
export CMAKE_PREFIX_PATH="$_teleop_master_deps${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$_teleop_master_deps/lib/aarch64-linux-gnu:$_teleop_master_deps/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ -f "$_teleop_master_root/install/local_setup.bash" ]]; then
  source "$_teleop_master_root/install/local_setup.bash"
fi
unset _teleop_master_root _teleop_master_deps
