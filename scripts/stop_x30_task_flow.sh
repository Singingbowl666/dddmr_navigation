#!/usr/bin/env bash
# Stop X30 localization/navigation/task launches, including orphaned Docker nodes.
set -eo pipefail
dry_run=false
case "${1:-}" in
  '') ;;
  --dry-run) dry_run=true ;;
  -h|--help)
    echo 'Usage: bash scripts/stop_x30_task_flow.sh [--dry-run]'
    echo 'Stops X30 task backend, navigation, localization and clocked bag playback.'
    echo 'Preserves ROS master, bridge, live sensor/PTZ drivers and topic observers.'
    echo 'Scope: this ROS_MASTER_URI, ROS_DOMAIN_ID and workspace; no global pkill.'
    exit 0 ;;
  *) echo "ERROR: unknown option: $1" >&2; exit 2 ;;
esac
[[ $# -le 1 ]] || exit 2
nav_container="${NAV_CONTAINER:-dddmr_humble_dev}"
nav_workspace="${ROS2_WS:-/root/dddmr_navigation}"
localization_workspace="${ROS1_WS:-/home/ysc/x30_ws/uav_localization}"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# Share the same bounded process cleanup on the host and inside Docker. Save
# start times so a recycled PID can never be mistaken for a selected process.
cleanup_code="$(cat <<'PY'
import os, signal, sys, time
from pathlib import Path
from urllib.parse import urlparse
side, phase, workspace, domain, master, dry_run = sys.argv[1:]
def master_key(uri):
    value = urlparse(uri)
    host = value.hostname
    if host in ('localhost', '127.0.0.1', '::1'): host = 'loopback'
    return host, value.port or 11311
def read(pid):
    try:
        root = Path('/proc') / str(pid)
        stat = (root/'stat').read_text().rsplit(')', 1)[1].split()
        if stat[0] == 'Z': return None
        args = (root/'cmdline').read_bytes().decode(errors='replace').strip('\0').split('\0')
        env = dict(part.split('=', 1) for part in (root/'environ').read_bytes().decode(errors='replace').split('\0') if '=' in part)
        return dict(pid=int(pid), ppid=int(stat[1]), started=stat[19], args=args, env=env)
    except (OSError, ValueError): return None
def matches(item):
    args, env = item['args'], item['env']
    if side == 'container':
        if env.get('ROS_DOMAIN_ID', '0') != domain: return False
        package, launch = ('x30_task_executor', 'task_executor.launch.py') if phase == 'backend' else ('p2p_move_base', 'x30_ig_loc_navigation.launch')
        if phase == 'navigation' and any(args[i:i+3] == ['launch', 'x30_task_executor', 'navigation_control.launch.py'] for i in range(len(args)-2)): return True
        if any(args[i:i+3] == ['launch', package, launch] for i in range(len(args)-2)): return True
        names = {'task_executor'} if phase == 'backend' else {'p2p_move_base_node','global_planner_node','pcl_publisher','clicked2goal.py','navigation_control'}
        return any(arg.startswith(workspace+'/install/') and Path(arg).name in names for arg in args[:2])
    if master_key(env.get('ROS_MASTER_URI', 'http://localhost:11311')) != master_key(master): return False
    if phase == 'backend':
        return (any(Path(arg).name == 'start_x30_task_backend.sh' for arg in args[:2]) or
                ('roslaunch' in [Path(arg).name for arg in args[:2]] and 'x30_task_gen' in args and 'node_name:=task_executor_task_gen' in args))
    if any(Path(arg).name in {'localization_control.py', 'task_log_collector.py', 'start_x30_localization_control.sh'} for arg in args[:2]): return True
    if 'roslaunch' in [Path(arg).name for arg in args[:2]] and 'x30_localization_control' in args: return True
    if any(args[i:i+2] == ['ig_loc', 'x30.launch'] for i in range(len(args)-1)): return True
    if any(arg.startswith(workspace+'/') and Path(arg).name == 'ig_loc_node' for arg in args[:2]): return True
    return '--clock' in args and (any(arg.endswith('/rosbag/play') for arg in args[:2]) or
                                  any(args[i:i+2] == ['rosbag','play'] for i in range(len(args)-1)))
snapshot = {int(p.name): item for p in Path('/proc').glob('[0-9]*') if (item := read(p.name))}
selected = {pid for pid,item in snapshot.items() if pid != os.getpid() and matches(item)}
while True:
    children = {pid for pid,item in snapshot.items() if item['ppid'] in selected}
    if children <= selected: break
    selected |= children
if not selected:
    print(side, phase, ': no matching processes', flush=True)
    raise SystemExit(0)
for pid in sorted(selected):
    print(('Would stop' if dry_run == 'true' else 'Stopping'), side, phase, pid, ' '.join(snapshot[pid]['args']), flush=True)
if dry_run == 'true': raise SystemExit(0)
def active(pid):
    current = read(pid)
    return current and current['started'] == snapshot[pid]['started']
def send(pid, sig):
    if active(pid):
        try: os.kill(pid, sig)
        except ProcessLookupError: pass
roots = {pid for pid in selected if snapshot[pid]['ppid'] not in selected}
for pid in roots: send(pid, signal.SIGINT if side == 'container' else signal.SIGTERM)
deadline = time.monotonic()+10
while any(active(pid) for pid in selected) and time.monotonic()<deadline: time.sleep(.1)
for pid in selected: send(pid, signal.SIGTERM)
deadline = time.monotonic()+5
while any(active(pid) for pid in selected) and time.monotonic()<deadline: time.sleep(.1)
remaining = [pid for pid in selected if active(pid)]
if remaining: raise SystemExit('ERROR: processes did not stop: '+str(remaining))
PY
)"
container_running=false
if command -v docker >/dev/null && [[ "$(docker inspect --format '{{.State.Running}}' "$nav_container" 2>/dev/null || true)" == true ]]; then
  container_running=true
fi
stop_container_phase() {
  "$container_running" || return 0
  docker exec "$nav_container" python3 -c "$cleanup_code" \
    container "$1" "$nav_workspace" "$ROS_DOMAIN_ID" "$ROS_MASTER_URI" "$dry_run"
}
stop_host_phase() {
  python3 -c "$cleanup_code" host "$1" "$localization_workspace" \
    "$ROS_DOMAIN_ID" "$ROS_MASTER_URI" "$dry_run"
}

# Let the executor cancel its held goal before taking navigation down.
if "$container_running" && ! "$dry_run"; then
  docker exec -e ROS_DOMAIN_ID -e ROS_LOCALHOST_ONLY=0 \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    -e STOP_WS="$nav_workspace" "$nav_container" bash -c '
      source /opt/ros/humble/setup.bash
      source "$STOP_WS/install/setup.bash"
      timeout 6s ros2 service call /task_executor/cancel std_srvs/srv/Trigger "{}"
    ' || true
fi
stop_container_phase backend
stop_host_phase backend
stop_host_phase navigation
stop_container_phase navigation
if "$dry_run"; then
  echo 'Dry run complete; no signals sent or services called.'
else
  echo 'Stopped X30 task/localization/navigation/bag processes. Old launch panes may now be closed.'
  echo 'ROS master, bridge, drivers and topic observers were preserved; /use_sim_time unchanged.'
fi
