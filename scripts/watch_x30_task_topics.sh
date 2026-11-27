#!/usr/bin/env bash
# Read-only ROS1 observers for the task request/planning/execution protocol.
set -euo pipefail

with_ptz=false
prepare_only=false
cmd_vel_topic=/dddmr_cmd_vel_test
while [[ $# -gt 0 ]]; do
  case "$1" in
    --with-ptz) with_ptz=true ;;
    --cmd-vel-topic)
      [[ $# -ge 2 && "$2" == /* ]] || { echo 'ERROR: --cmd-vel-topic needs an absolute topic name.' >&2; exit 2; }
      cmd_vel_topic="$2"; shift ;;
    --prepare-only) prepare_only=true ;;
    -h|--help)
      cat <<'EOF'
Usage: bash scripts/watch_x30_task_topics.sh [options]
  --with-ptz              Add PTZ command, status and result observers
  --cmd-vel-topic TOPIC   Velocity topic to observe (default /dddmr_cmd_vel_test)
  --prepare-only          Generate pane scripts/layout without opening subscribers

Run on the 106 desktop after starting the task stack, before sending a request.
One Terminator window contains one rostopic echo per pane, with separate logs.
This script only subscribes: it does not start the robot stack, publish messages,
change /use_sim_time, or control bag playback. Close the window to stop observers.
EOF
      exit 0 ;;
    *) echo "ERROR: unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
command -v terminator >/dev/null || { echo 'ERROR: terminator is missing.' >&2; exit 1; }
command -v setsid >/dev/null || { echo 'ERROR: setsid is missing.' >&2; exit 1; }
[[ -r /opt/ros/noetic/setup.bash ]] || { echo 'ERROR: ROS1 Noetic is missing.' >&2; exit 1; }
if ! "$prepare_only"; then
  [[ -n "${DISPLAY:-}" ]] || { echo 'ERROR: run from the 106 desktop (DISPLAY is unset).' >&2; exit 1; }
  # ROS setup scripts can reference unset shell variables.
  set +u
  source /opt/ros/noetic/setup.bash
  set -u
  rosparam list >/dev/null || { echo "ERROR: ROS1 master is unavailable: $ROS_MASTER_URI" >&2; exit 1; }
fi

names=(localization_command localization_status navigation_status request plan feedback execution task_status capture remaining execute_signal continue_signal velocity)
topics=(/dog/need_odom /dog/localization_status /dog/navigation_status /dog/task_req /dog/task_plan /dog/task_req_fdb /task_executor/status /dog/task_status
        /dog/continue_exec_query /dog/unfinished_task_req /dog/task_exec /dog/continue_exec "$cmd_vel_topic")
if "$with_ptz"; then
  names+=(ptz_command ptz_status ptz_result)
  topics+=(/dog/ptz_cmd /dog/ptz_status /dog/ptz_result)
fi
runtime_dir="$(mktemp -d /tmp/x30_task_watch.XXXXXX)"
for i in "${!names[@]}"; do
  name="${names[i]}"
  topic="${topics[i]}"
  {
    cat <<'EOF'
#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
export PYTHONUNBUFFERED=1
EOF
    printf 'export ROS_MASTER_URI=%q\n' "$ROS_MASTER_URI"
    printf 'topic=%q\nlog=%q\n' "$topic" "$runtime_dir/$name.log"
    cat <<'EOF'
printf '\033]0;%s\007' "$topic"
echo "=== $topic ==="
echo "Log: $log"
echo 'Waiting for messages. A paused bag/no publisher can cause a simulated-time warning.'
observer_pid=''
cleanup() {
  trap - EXIT INT TERM HUP
  if [[ -n "$observer_pid" ]]; then
    kill -TERM -- "-$observer_pid" 2>/dev/null || true
    wait "$observer_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
# Own this pipeline's process group so closing a pane also stops echo and tee.
setsid bash -c 'set -o pipefail; rostopic echo "$1" 2>&1 | tee -a "$2"' task_watch "$topic" "$log" &
observer_pid=$!
status=0
wait "$observer_pid" || status=$?
exit "$status"
EOF
  } > "$runtime_dir/$name.sh"
  chmod +x "$runtime_dir/$name.sh"
  bash -n "$runtime_dir/$name.sh"
done

# Four columns, each split into rows. Preserve the order used in the test guide.
{
  cat <<'EOF'
[global_config]
[keybindings]
[profiles]
  [[task_watch]]
    exit_action = hold
    scrollback_infinite = True
[layouts]
  [[task_watch]]
    [[[window0]]]
      type = Window
      parent = ""
      size = 1800, 1050
EOF
  emit_tree() {
    local parent="$1" order="$2" start="$3" count="$4" columns="$5" name left split
    if (( count == 1 )); then
      name="${names[start]}"
      printf '    [[[%s]]]\n      type = Terminal\n      parent = %s\n      order = %s\n      profile = task_watch\n      command = %s/%s.sh\n' \
        "$name" "$parent" "$order" "$runtime_dir" "$name"
      return
    fi
    name="split_${start}_${count}_${columns}"
    split=VPaned
    if (( columns > 1 )); then
      split=HPaned
    fi
    printf '    [[[%s]]]\n      type = %s\n      parent = %s\n      order = %s\n      ratio = 0.5\n' "$name" "$split" "$parent" "$order"
    left=$((count / 2))
    columns=$((columns > 1 ? columns / 2 : 1))
    emit_tree "$name" 0 "$start" "$left" "$columns"
    emit_tree "$name" 1 "$((start + left))" "$((count - left))" "$columns"
  }
  emit_tree window0 0 0 "${#names[@]}" 4
  echo '[plugins]'
} > "$runtime_dir/terminator.conf"
printf '%s\n' "${topics[@]}" > "$runtime_dir/topics.txt"
echo "Observing ${#topics[@]} topics; scripts and logs: $runtime_dir"
echo "Test guide: $script_dir/../docs/x30_task_flow_test.md"
if "$prepare_only"; then
  echo 'Prepared only; no window or subscribers started.'
  exit 0
fi
terminator --no-dbus --config="$runtime_dir/terminator.conf" --layout=task_watch \
  --title='X30 task topic observers' > "$runtime_dir/terminator.log" 2>&1 &
window_pid=$!
echo "$window_pid" > "$runtime_dir/terminator.pid"
sleep 1
if ! kill -0 "$window_pid" 2>/dev/null; then
  cat "$runtime_dir/terminator.log" >&2
  exit 1
fi
echo 'Observers opened. Wait for the panes to initialize, then send your task in another terminal.'
echo 'Close this Terminator window to stop these observers; robot nodes keep running.'
