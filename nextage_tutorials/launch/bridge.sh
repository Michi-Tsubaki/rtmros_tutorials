#!/bin/bash

# Usage: ./bridge.sh [--debug] [launch arguments, e.g. log_level:=debug]
bridge_debug=false
if [[ ${1:-} == --debug ]]; then
  bridge_debug=true
  shift
fi
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || exit 1

source ~/catkin_ws/devel/setup.bash || exit 1
rossetmaster "${NEXTAGE_HOST:?Set NEXTAGE_HOST before starting the bridge}" || exit 1
rossetip || exit 1
source ~/colcon_ws/install/setup.bash || exit 1

# Allow one local bridge per master while giving each launch a fresh ROS 1 name.
bridge_state_dir="${ROS_HOME:-$HOME/.ros}"
mkdir -p -- "$bridge_state_dir" || exit 1
bridge_master_key="${ROS_MASTER_URI//[^a-zA-Z0-9]/_}"
exec 9>"$bridge_state_dir/nextage_bridge_$bridge_master_key.lock"
flock -n 9 || { echo 'A local Nextage bridge is already running for this ROS master.' >&2; exit 1; }
ros1_node_name="nextage_dynamic_bridge_${ROS_IP//./_}_$$"
bridge_args=("ros1_node_name:=$ros1_node_name" "$@")

if ! "$bridge_debug"; then
  exec ros2 launch "$bridge_dir/raw/ros1bridge.launch.xml" "${bridge_args[@]}"
fi

command -v gdb >/dev/null || { echo 'Debug mode requires gdb.' >&2; exit 1; }
bridge_log_root="${ROS_LOG_DIR:-${ROS_HOME:-$HOME/.ros}/log}"
mkdir -p -- "$bridge_log_root" || exit 1
bridge_debug_dir="$(mktemp -d "$bridge_log_root/bridge-debug-$(date +%Y%m%d-%H%M%S)-XXXXXX")" || exit 1
export ROS_LOG_DIR="$bridge_debug_dir"
echo "Bridge debug log: $bridge_debug_dir/console.log"
# Stop at a fatal signal and record all threads before GDB exits.
# Keep normal logging by default: verbose logging can alter race timing.
set -o pipefail
ros2 launch "$bridge_dir/raw/ros1bridge.launch.xml" \
  "debug_prefix:=gdb --batch -ex 'set pagination off' -ex 'run' -ex 'thread apply all bt full' --args" \
  "${bridge_args[@]}" 2>&1 | tee "$bridge_debug_dir/console.log"
