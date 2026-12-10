#!/bin/bash

# Usage: ./bridge.sh [--debug] [launch arguments, e.g. log_level:=debug]
bridge_debug=false
if [[ ${1:-} == --debug ]]; then
  bridge_debug=true
  shift
fi
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || exit 1
: "${NEXTAGE_HOST:?Set NEXTAGE_HOST to the NEXTAGE host before starting the bridge}"

# ros1_bridge needs both workspaces. Let each setup set its ROS distro marker.
unset ROS_DISTRO
source ~/catkin_ws/devel/setup.bash || exit 1
rossetmaster "$NEXTAGE_HOST" || exit 1
rossetip || exit 1

unset ROS_DISTRO
source ~/colcon_ws/install/setup.bash || exit 1
bridge_launch="$bridge_dir/raw/ros1bridge.launch.xml"
ros1_node_name="nextage_dynamic_bridge_${ROS_IP//./_}_$$"
bridge_args=("ros1_node_name:=$ros1_node_name" "$@")

for arg in "$@"; do
  case "$arg" in
    -h|--help|-s|--show-args|-p|--print)
      exec ros2 launch "$bridge_launch" "${bridge_args[@]}"
      ;;
  esac
done
if "$bridge_debug"; then
  command -v gdb >/dev/null || { echo 'Debug mode requires gdb.' >&2; exit 1; }
fi

# Serialize restarts separately from the lock held for the lifetime of the launch.
bridge_state_dir="${ROS_HOME:-$HOME/.ros}"
mkdir -p -- "$bridge_state_dir" || exit 1
bridge_master_key="${ROS_MASTER_URI//[^a-zA-Z0-9]/_}"
bridge_lock="$bridge_state_dir/nextage_bridge_$bridge_master_key.lock"
exec 8>"$bridge_lock.restart" || exit 1
flock 8 || exit 1

stop_previous_bridge() {
  python3 - "$bridge_launch" <<'PY'
import os
from pathlib import Path
import re
import select
import signal
import sys

master_env = os.fsencode("ROS_MASTER_URI=" + os.environ["ROS_MASTER_URI"])
launch_file = os.fsencode(sys.argv[1])
remap = re.compile(rb"__name:=nextage_dynamic_bridge(?:_[\w]+_\d+)?")


def stop_previous(is_launcher):
    for proc in Path("/proc").iterdir():
        if not proc.name.isdecimal():
            continue
        pid = int(proc.name)
        try:
            pidfd = os.pidfd_open(pid)
        except ProcessLookupError:
            continue
        try:
            argv = (proc / "cmdline").read_bytes().split(b"\0")
            if is_launcher:
                matches = any(
                    os.path.basename(arg) == b"ros2" and
                    argv[index + 1:index + 3] == [b"launch", launch_file]
                    for index, arg in enumerate(argv)
                )
            else:
                matches = (
                    os.path.basename(argv[0]) in (b"dynamic_bridge", b"gdb") and
                    any(os.path.basename(arg) == b"dynamic_bridge" for arg in argv) and
                    any(remap.fullmatch(arg) for arg in argv)
                )
            if not matches or proc.stat().st_uid != os.getuid():
                continue
            if master_env not in (proc / "environ").read_bytes().split(b"\0"):
                continue

            print(f"Stopping previous Nextage bridge process {pid}.", flush=True)
            exited = select.poll()
            exited.register(pidfd, select.POLLIN)
            for sig, wait_ms in ((signal.SIGINT, 12000), (signal.SIGTERM, 3000),
                                 (signal.SIGKILL, 2000)):
                signal.pidfd_send_signal(pidfd, sig)
                if exited.poll(wait_ms):
                    break
            else:
                sys.exit(f"Previous Nextage bridge process {pid} did not exit.")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        finally:
            os.close(pidfd)


stop_previous(is_launcher=True)
stop_previous(is_launcher=False)
PY
}

stop_previous_bridge || exit 1
exec 9>"$bridge_lock" || exit 1
if ! flock -w 2 9; then
  # A concurrent invocation may have been between locking and exec during the scan.
  stop_previous_bridge || exit 1
  if ! flock -w 5 9; then
    printf 'Could not acquire the Nextage bridge lock for %s.\n' "$ROS_MASTER_URI" >&2
    exit 1
  fi
fi
exec 8>&-

printf 'Starting Nextage bridge in ROS_DOMAIN_ID=%s. Wait for the bridge process to start.\n' "${ROS_DOMAIN_ID:-0}"

if ! "$bridge_debug"; then
  exec ros2 launch "$bridge_launch" "${bridge_args[@]}"
fi

bridge_log_root="${ROS_LOG_DIR:-${ROS_HOME:-$HOME/.ros}/log}"
mkdir -p -- "$bridge_log_root" || exit 1
bridge_debug_dir="$(mktemp -d "$bridge_log_root/bridge-debug-$(date +%Y%m%d-%H%M%S)-XXXXXX")" || exit 1
export ROS_LOG_DIR="$bridge_debug_dir"
echo "Bridge debug log: $bridge_debug_dir/console.log"
# Stop at a fatal signal and record all threads before GDB exits.
# Keep normal logging by default: verbose logging can alter race timing.
set -o pipefail
ros2 launch "$bridge_launch" \
  "debug_prefix:=gdb --batch -ex 'set pagination off' -ex 'run' -ex 'thread apply all bt full' --args" \
  "${bridge_args[@]}" 2>&1 | tee "$bridge_debug_dir/console.log"
