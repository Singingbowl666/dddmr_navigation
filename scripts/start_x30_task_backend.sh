#!/usr/bin/env bash
# Start the documented backend handshake. Localization/navigation remain external.
set -eo pipefail
nav_container="${NAV_CONTAINER:-dddmr_humble_dev}"
nav_workspace="${ROS2_WS:-/root/dddmr_navigation}"
generator_workspace="${TASK_GEN_WS:-/home/ysc/x30_ws/task_gen_ws}"
[[ -r "$generator_workspace/start_task_gen.sh" ]] || { echo 'Task generator workspace is missing.' >&2; exit 1; }
source /opt/ros/noetic/setup.bash
rosparam list >/dev/null || { echo 'ROS1 master is unavailable.' >&2; exit 1; }
systemctl is-active --quiet ros1_bridge.service || { echo 'ros1_bridge.service must be active.' >&2; exit 1; }
if [[ "$(docker inspect --format '{{.State.Running}}' "$nav_container")" != true ]]; then
  docker start "$nav_container" >/dev/null
fi
if docker exec "$nav_container" pgrep -f "^/usr/bin/python3 $nav_workspace/install/x30_task_executor/lib/x30_task_executor/task_executor " >/dev/null; then
  echo 'A task executor is already running; stop it before starting backend mode.' >&2
  exit 1
fi
runtime_dir="$(mktemp -d /tmp/x30_task_backend.XXXXXX)"
generator_pid=''
executor_pid=''
cleanup() {
  trap - EXIT INT TERM
  if [[ -r "$runtime_dir/ros2_launch.pid" ]]; then
    docker exec -e EXECUTOR_PIDFILE="$runtime_dir/ros2_launch.pid" "$nav_container" python3 -c '
import os, signal
from pathlib import Path
try:
    pid = int(Path(os.environ["EXECUTOR_PIDFILE"]).read_text())
    command = Path("/proc/%d/cmdline" % pid).read_bytes()
    if b"x30_task_executor" in command and b"launch" in command:
        os.kill(pid, signal.SIGINT)
except (OSError, ValueError):
    pass
' || true
  fi
  if [[ -n "$executor_pid" ]]; then wait "$executor_pid" 2>/dev/null || true; fi
  if [[ -n "$generator_pid" ]]; then
    # A background shell command may inherit SIGINT ignored. roslaunch handles
    # SIGTERM as a normal shutdown request, including its child nodes.
    kill -TERM "$generator_pid" 2>/dev/null || true
    wait "$generator_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if ! rosnode list | grep -Fxq /task_executor_task_gen; then
  bash "$generator_workspace/start_task_gen.sh" node_name:=task_executor_task_gen \
    request_topic:=/dog/task_req result_topic:=/dog/task_plan include_request:=true \
    > "$runtime_dir/task_gen.log" 2>&1 &
  generator_pid=$!
fi
echo "Backend mode: waiting for /dog/task_req, then /dog/task_exec"
echo "Runtime logs: $runtime_dir"
# This launch has no keyboard input. A background command gets /dev/null as
# stdin even when this script is in Terminator, so docker exec -it would fail
# with "the input device is not a TTY". Keep stdout attached without a TTY.
docker exec -e EXECUTOR_WS="$nav_workspace" \
  -e EXECUTOR_PIDFILE="$runtime_dir/ros2_launch.pid" -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}" \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  "$nav_container" bash -c '
    source /opt/ros/humble/setup.bash
    source "$EXECUTOR_WS/install/setup.bash"
    echo $$ > "$EXECUTOR_PIDFILE"
    exec ros2 launch x30_task_executor task_executor.launch.py \
      backend_enabled:=true auto_start:=false "$@"
  ' task_backend "$@" &
executor_pid=$!
wait "$executor_pid"
