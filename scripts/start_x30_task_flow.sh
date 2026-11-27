#!/usr/bin/env bash
# Desktop entry point for the complete task-request -> planner -> executor flow.
set -eo pipefail

mode=live
prepare_only=false
with_ptz=false
motion=false
bag_path="${BAG_PATH:-/home/ysc/bag_record/2026-10-20-16-14-13.bag}"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --live) mode=live ;;
    --bag) mode=bag ;;
    --bag-path) [[ $# -ge 2 ]] || exit 2; mode=bag; bag_path="$2"; shift ;;
    --with-ptz) with_ptz=true ;;
    --motion) motion=true ;;
    --prepare-only) prepare_only=true ;;
    -h|--help)
      cat <<'EOF'
Usage: bash scripts/start_x30_task_flow.sh [--live | --bag] [options]
  --bag-path FILE   Use another ROS1 bag (implies --bag)
  --with-ptz        Start the existing PTZ node if it is not already reachable
  --motion         Live mode only: publish navigation velocity to /cmd_vel
  --prepare-only   Check dependencies and generate pane scripts without starting nodes

Default: live driver input; velocity output /dddmr_cmd_vel_test.
One Terminator window: localization, navigation/RViz, task backend, command shell;
bag mode adds paused bag playback; --with-ptz adds PTZ when needed.
Localization waits for start_loc; a successful task_plan triggers stop/start
using its map ID and start leaf pose. No task is published automatically.
Live lidar/IMU drivers and ROS1 master must already be running for --live.
For --bag, stop the live lidar/IMU publishers first; this script preserves drivers.
ros1_bridge.service must already be active (sudo systemctl start ros1_bridge.service).
Environment: ROS1_WS, ROS2_WS, NAV_CONTAINER, TASK_GEN_WS, PTZ_WS,
ROS_MASTER_URI, BAG_PATH, BAG_RATE. Map files come from maps/<map ID>/.
EOF
      exit 0 ;;
    *) echo "ERROR: unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done
[[ "$mode" != bag || "$motion" == false ]] || { echo 'ERROR: --motion is only valid with --live.' >&2; exit 2; }

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros1_ws="${ROS1_WS:-/home/ysc/x30_ws/uav_localization}"
ros2_ws="${ROS2_WS:-/root/dddmr_navigation}"
nav_container="${NAV_CONTAINER:-dddmr_humble_dev}"
task_gen_ws="${TASK_GEN_WS:-/home/ysc/x30_ws/task_gen_ws}"
ptz_ws="${PTZ_WS:-/home/ysc/gl_dog_detection_alg}"
bag_rate="${BAG_RATE:-1.0}"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export ROS1_WS="$ros1_ws" ROS2_WS="$ros2_ws" NAV_CONTAINER="$nav_container" TASK_GEN_WS="$task_gen_ws"
sim_time=false
publish_lidar_tf=false
cmd_vel_topic=/dddmr_cmd_vel_test
[[ "$mode" != bag ]] || { sim_time=true; publish_lidar_tf=true; }
[[ "$motion" == false ]] || cmd_vel_topic=/cmd_vel

command -v terminator >/dev/null || { echo 'ERROR: terminator is missing.' >&2; exit 1; }
command -v docker >/dev/null || { echo 'ERROR: docker is missing.' >&2; exit 1; }
[[ -n "${DISPLAY:-}" ]] || { echo 'ERROR: run this script from the 106 desktop (DISPLAY is unset).' >&2; exit 1; }
for path in "$ros1_ws/devel/setup.bash" "$task_gen_ws/devel/setup.bash" "$script_dir/start_x30_task_backend.sh" "$script_dir/start_x30_localization_control.sh" "$task_gen_ws/src/x30_localization_control/launch/localization_control.launch"; do
  [[ -r "$path" ]] || { echo "ERROR: missing $path" >&2; exit 1; }
done
if [[ "$mode" == bag ]]; then
  [[ -r "$bag_path" ]] || { echo "ERROR: missing bag: $bag_path" >&2; exit 1; }
  python3 -c 'import math,sys; x=float(sys.argv[1]); assert math.isfinite(x) and x>0' "$bag_rate"
fi
source /opt/ros/noetic/setup.bash
rosparam list >/dev/null || { echo 'ERROR: ROS1 master is unavailable.' >&2; exit 1; }
systemctl is-active --quiet ros1_bridge.service || { echo 'ERROR: run sudo systemctl start ros1_bridge.service first.' >&2; exit 1; }
if [[ "$(docker inspect --format '{{.State.Running}}' "$nav_container")" != true ]]; then
  if "$prepare_only"; then
    echo "ERROR: start the container before preparation: docker start $nav_container" >&2
    exit 1
  fi
  docker start "$nav_container" >/dev/null
fi
docker exec -e FLOW_WS="$ros2_ws" "$nav_container" bash -c '
  for path in "$FLOW_WS/install/setup.bash" "$FLOW_WS/install/x30_task_executor/share/x30_task_executor/launch/task_executor.launch.py" "$FLOW_WS/install/x30_task_executor/share/x30_task_executor/launch/navigation_control.launch.py"; do
    [[ -r "$path" ]] || { echo "ERROR: missing $path" >&2; exit 1; }
  done
'

# Do not replace an executor holding a goal or restart an existing navigation stack.
if ! "$prepare_only"; then
  if pgrep -f '[/]ig_loc/ig_loc_node( |$)|[r]oslaunch ig_loc x30.launch|[/]rosbag/play( |$)|[r]osbag play|[l]ocalization_control.py|[t]ask_log_collector.py|[r]oslaunch x30_localization_control' >/dev/null; then
    echo 'ERROR: localization or bag playback is already running.' >&2
    echo "Stop the previous flow first: bash $script_dir/stop_x30_task_flow.sh" >&2
    exit 1
  fi
  if docker exec "$nav_container" pgrep -f '[/](p2p_move_base_node|global_planner_node|task_executor|navigation_control)( |$)|[r]os2 launch (p2p_move_base|x30_task_executor)' >/dev/null; then
    echo 'ERROR: navigation or a task executor is already running.' >&2
    echo "Stop the previous flow first: bash $script_dir/stop_x30_task_flow.sh" >&2
    exit 1
  fi
  # Query actual publishers, excluding dead registrations and the ROS bridge itself.
  FLOW_MODE="$mode" python3 - <<'PY'
import os, sys
import rosgraph, rosnode
from xmlrpc.client import ServerProxy
master = rosgraph.Master('/x30_task_flow_check')
publishers = dict(master.getSystemState()[0])
found = {}
for topic in ('/lidar_points', '/imu/data'):
    live = []
    for node in publishers.get(topic, []):
        uri = rosnode.get_api_uri(master, node)
        if not uri:
            continue
        try:
            # XMLRPC has no per-call timeout; use the socket default for this helper.
            import socket
            socket.setdefaulttimeout(2)
            pid = ServerProxy(uri).getPid('/x30_task_flow_check')[2]
            if os.path.exists('/proc/%d/cmdline' % pid):
                command = open('/proc/%d/cmdline' % pid, 'rb').read()
                if b'dynamic_bridge' in command:
                    continue
            live.append(node)
        except Exception:
            continue
    found[topic] = live
if os.environ['FLOW_MODE'] == 'bag' and any(found.values()):
    sys.exit('ERROR: stop the live lidar/IMU publishers before --bag: ' + repr(found))
if os.environ['FLOW_MODE'] == 'live' and not all(found.values()):
    sys.exit('ERROR: live mode needs both lidar and IMU publishers: ' + repr(found))
print('Sensor publishers:', found)
PY
fi

start_ptz=false
if "$with_ptz"; then
  if python3 - <<'PY'
import socket, rosgraph, rosnode
from xmlrpc.client import ServerProxy
socket.setdefaulttimeout(2)
try:
    uri = rosnode.get_api_uri(rosgraph.Master('/x30_ptz_check'), '/ptz_control_node')
    assert uri and ServerProxy(uri).getPid('/x30_ptz_check')[0] == 1
except Exception:
    raise SystemExit(1)
PY
  then
    echo 'Reusing the running /ptz_control_node.'
  else
    [[ -r "$ptz_ws/devel/setup.bash" ]] || { echo "ERROR: missing PTZ workspace: $ptz_ws" >&2; exit 1; }
    start_ptz=true
  fi
fi

runtime_dir="$(mktemp -d /tmp/x30_task_flow.XXXXXX)"
write_pane() {
  local name="$1"; shift
  {
    echo '#!/usr/bin/env bash'
    echo 'set -eo pipefail'
    printf 'export ROS_MASTER_URI=%q ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0\n' "$ROS_MASTER_URI"
    printf 'export ROS1_WS=%q\n' "$ros1_ws"
    printf 'export ROS2_WS=%q NAV_CONTAINER=%q TASK_GEN_WS=%q\n' "$ros2_ws" "$nav_container" "$task_gen_ws"
    printf '%s\n' "$@"
  } > "$runtime_dir/$name.sh"
  chmod +x "$runtime_dir/$name.sh"
}
printf -v loc_command 'exec bash %q' "$script_dir/start_x30_localization_control.sh"
write_pane localization "$loc_command"

printf -v nav_inner 'source /opt/ros/humble/setup.bash && source %q && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4 && exec ros2 launch x30_task_executor navigation_control.launch.py use_sim_time:=%q cmd_vel_topic:=%q publish_base_to_lidar:=%q' \
  "$ros2_ws/install/setup.bash" "$sim_time" "$cmd_vel_topic" "$publish_lidar_tf"
printf -v nav_command 'exec docker exec -it -e DISPLAY -e XAUTHORITY=/tmp/dddmr_x30.Xauthority -e ROS_DOMAIN_ID=0 -e ROS_LOCALHOST_ONLY=0 %q bash -c %q' "$nav_container" "$nav_inner"
write_pane navigation "$nav_command"
printf -v backend_command 'exec bash %q use_sim_time:=%q' "$script_dir/start_x30_task_backend.sh" "$sim_time"
write_pane backend "$backend_command"
write_pane commands 'source /opt/ros/noetic/setup.bash' \
  "echo 'Read docs/x30_task_flow_test.md; publish /dog/task_req, wait for map restart/self-check success, then /dog/task_exec.'" \
  "echo 'Velocity output: $cmd_vel_topic. No task is sent automatically.'" \
  'exec bash --noprofile --norc -i'
panes=(localization navigation backend commands)
if [[ "$mode" == bag ]]; then
  printf -v bag_command 'exec rosbag play --clock --pause --rate %q %q' "$bag_rate" "$bag_path"
  printf -v wait_nav 'until docker exec %q pgrep -f %q >/dev/null; do sleep 1; done' \
    "$nav_container" "^$ros2_ws/install/x30_task_executor/lib/x30_task_executor/navigation_control "
  write_pane bag 'source /opt/ros/noetic/setup.bash' \
    'until rosnode ping -c 1 /x30_localization_control >/dev/null 2>&1; do sleep 1; done' \
    "$wait_nav" 'sleep 2' \
    "echo 'Bag starts PAUSED. Click this pane, then press Space to play/pause; Ctrl+C exits.'" \
    "echo 'You can test task request/planning while paused; send start_loc before playback; localization self-check needs playback.'" "$bag_command"
  panes+=(bag)
fi
if "$start_ptz"; then
  printf -v ptz_setup '%q' "$ptz_ws/devel/setup.bash"
  write_pane ptz 'source /opt/ros/noetic/setup.bash' "source $ptz_setup" \
    'exec rosrun dog_detection ptz_control_node.py'
  panes+=(ptz)
fi

# Binary split tree: 4-6 terminals in a single Terminator window.
{
  cat <<'EOF'
[global_config]
[keybindings]
[profiles]
  [[task_flow]]
    exit_action = hold
    scrollback_infinite = True
[layouts]
  [[task_flow]]
    [[[window0]]]
      type = Window
      parent = ""
      size = 1600, 1000
EOF
  emit_tree() {
    local parent="$1" order="$2" start="$3" count="$4" name left
    if (( count == 1 )); then
      name="${panes[start]}"
      printf '    [[[%s]]]\n      type = Terminal\n      parent = %s\n      order = %s\n      profile = task_flow\n      command = %s/%s.sh\n' "$name" "$parent" "$order" "$runtime_dir" "$name"
    else
      name="split_${start}_${count}"
      printf '    [[[%s]]]\n      type = %s\n      parent = %s\n      order = %s\n      ratio = 0.5\n' "$name" "$([[ "$parent" == window0 ]] && echo VPaned || echo HPaned)" "$parent" "$order"
      left=$((count / 2))
      emit_tree "$name" 0 "$start" "$left"
      emit_tree "$name" 1 "$((start + left))" "$((count - left))"
    fi
  }
  emit_tree window0 0 0 "${#panes[@]}"
  echo '[plugins]'
} > "$runtime_dir/terminator.conf"
for pane_script in "$runtime_dir/"*.sh; do bash -n "$pane_script"; done
echo "Mode: $mode; use_sim_time: $sim_time; velocity output: $cmd_vel_topic"
echo "Runtime scripts/logs: $runtime_dir"
if "$prepare_only"; then
  echo 'Preparation complete. No nodes started; /use_sim_time unchanged.'
  exit 0
fi
rosparam set /use_sim_time "$sim_time"
desktop_xauthority="${XAUTHORITY:-$HOME/.Xauthority}"
if [[ -r "$desktop_xauthority" ]]; then
  docker cp "$desktop_xauthority" "$nav_container:/tmp/dddmr_x30.Xauthority" >/dev/null
fi
terminator --no-dbus --config="$runtime_dir/terminator.conf" --layout=task_flow \
  --title='X30 task request, planning and execution' > "$runtime_dir/terminator.log" 2>&1 &
terminator_pid=$!
echo "$terminator_pid" > "$runtime_dir/terminator.pid"
sleep 1
if ! kill -0 "$terminator_pid" 2>/dev/null; then
  cat "$runtime_dir/terminator.log" >&2
  exit 1
fi
echo "Opened one Terminator window with ${#panes[@]} panes. Close each launch with Ctrl+C when finished."
