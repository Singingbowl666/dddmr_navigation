#!/usr/bin/env bash
set -euo pipefail
if [[ "${1:-}" == --backend ]]; then
  shift
  exec bash "$(dirname -- "${BASH_SOURCE[0]}")/start_x30_task_backend.sh" "$@"
fi
if [[ $# -lt 1 || ! -f "$1" ]]; then
  echo "Usage: $0 /path/generated_task.json [--preview] [ros2 launch arguments...] | --backend [ros2 launch arguments...]" >&2
  exit 2
fi
task_path="$(realpath -- "$1")"
shift
preview=false
if [[ "${1:-}" == --preview ]]; then preview=true; shift; fi
nav_container="${NAV_CONTAINER:-dddmr_humble_dev}"
nav_workspace="${ROS2_WS:-/root/dddmr_navigation}"
domain_id="${ROS_DOMAIN_ID:-0}"
docker inspect "$nav_container" >/dev/null
snapshot="$(mktemp /tmp/x30_task_executor_input.XXXXXX.json)"
cp -- "$task_path" "$snapshot"
# The navigation container mounts host /tmp. Use docker cp for portability
# when another container does not share that directory.
if ! docker exec "$nav_container" test -r "$snapshot"; then
  docker cp "$snapshot" "$nav_container:$snapshot" >/dev/null
fi
echo "Task file snapshot: $snapshot"
echo "Preview only: $preview; ROS domain: $domain_id"
docker_options=(-i)
if [[ -t 0 && -t 1 ]]; then docker_options+=(-t); fi
exec docker exec "${docker_options[@]}" -e EXECUTOR_WS="$nav_workspace" \
  -e EXECUTOR_TASK_FILE="$snapshot" -e EXECUTOR_DRY_RUN="$preview" \
  -e ROS_DOMAIN_ID="$domain_id" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 "$nav_container" bash -c '
    source /opt/ros/humble/setup.bash
    source "$EXECUTOR_WS/install/setup.bash"
    exec ros2 launch x30_task_executor task_executor.launch.py \
      task_file:="$EXECUTOR_TASK_FILE" dry_run:="$EXECUTOR_DRY_RUN" "$@"
  ' task_executor "$@"
