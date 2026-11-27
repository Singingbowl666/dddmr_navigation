"""Load the navigation map selected by the ROS1 localization controller."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def process_info(pid):
    try:
        fields = Path('/proc/%d/stat' % pid).read_text().rsplit(')', 1)[1].split()
        return None if fields[0] == 'Z' else (int(fields[1]), fields[19])
    except (OSError, ValueError):
        return None


def descendant(pid, root):
    while pid > 1:
        if pid == root:
            return True
        info = process_info(pid)
        if not info:
            break
        pid = info[0]
    return False


def stop_process(process):
    owned = {int(p.name): process_info(int(p.name)) for p in Path('/proc').glob('[0-9]*')
             if descendant(int(p.name), process.pid)}
    def active():
        process.poll()
        return [pid for pid, old in owned.items() if old and process_info(pid) == old]
    for sig, seconds in ((signal.SIGINT, 6), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
        alive = active()
        if not alive:
            break
        targets = [process.pid] if sig == signal.SIGINT and process.pid in alive else alive
        for pid in targets:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        end = time.monotonic() + seconds
        while active() and time.monotonic() < end:
            time.sleep(.05)
    if active():
        raise RuntimeError('navigation processes did not stop')
    process.wait()


class NavigationControl(Node):
    def __init__(self):
        super().__init__('x30_navigation_control')
        self.declare_parameter('cmd_vel_topic', '/dddmr_cmd_vel_test')
        self.declare_parameter('publish_base_to_lidar', True)
        self.declare_parameter('start_rviz', True)
        self.desired = None
        self.current = None
        self.process = None
        self.loaded = None
        self.state = 'STOPPED'
        self.last_log = None
        self.localization_received = 0.
        self.console_thread = None
        self.stop_event = threading.Event()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/dog/navigation_status', qos)
        # ROS1 bridge may expose its latched input as a volatile ROS2 publisher.
        self.create_subscription(String, '/dog/localization_status', self.localizer, 10)
        self.create_subscription(String, '/navigation_map_info', self.map_info, qos)
        self.reset = self.create_client(Trigger, '/task_executor/map_reset')
        self.log_events = self.create_publisher(String, '/task_executor/log_events', 1000)
        self.publish('STOPPED', {}, 'waiting for start_loc')
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def localizer(self, message):
        try:
            value = json.loads(message.data)
            if isinstance(value, dict) and value.get('navigation_required') is True:
                self.desired = value
                self.localization_received = time.monotonic()
        except (ValueError, TypeError):
            pass

    def map_info(self, message):
        parts = message.data.split('|')
        if len(parts) == 3 and self.current:
            session, map_id, ground_topic = parts
            if session == self.current['session_id'] and map_id == self.current['map_id']:
                if ground_topic == '/navigation_maps/s' + session + '/ground':
                    self.loaded = dict(ground_topic=ground_topic)

    def publish(self, state, event, detail=''):
        self.state = state
        payload = dict(state=state, map_id=event.get('map_id', ''),
                       session_id=event.get('session_id', ''), detail=detail,
                       stop_request_id=event.get('stop_request_id'),
                       wall_time=time.time(), **(self.loaded or {}))
        if rclpy.ok():
            self.status.publish(String(data=json.dumps(payload)))
        key = (state, payload['map_id'], detail)
        if key != self.last_log:
            self.get_logger().info('%s map=%s %s' % key)
            self.last_log = key

    def reset_executor(self):
        if not self.reset.wait_for_service(timeout_sec=.2):
            return  # Navigation-only bringup has no task executor.
        future = self.reset.call_async(Trigger.Request())
        end = time.monotonic() + 10
        while not future.done() and time.monotonic() < end and rclpy.ok():
            time.sleep(.02)
        if not future.done() or not future.result().success:
            reason = future.result().message if future.done() else 'reset acknowledgment timed out'
            raise RuntimeError(reason)

    def stop_current(self, event):
        self.publish('STOPPING', event)
        self.reset_executor()
        if self.process is not None:
            stop_process(self.process)
            self.process = None
        if self.console_thread:
            self.console_thread.join(timeout=2)
            self.console_thread = None
        self.current = None
        self.loaded = None
        self.publish('STOPPED', event)

    def start(self, event):
        # Only consume controller-created snapshots in the shared /tmp mount.
        paths = [Path(event[k]) for k in ('navigation_map_pcd', 'navigation_ground_pcd')]
        for path in paths:
            if (path.parent.parent != Path('/tmp') or
                    not path.parent.name.startswith('x30_navigation_map.') or
                    not path.is_file() or path.resolve().parent != path.parent):
                raise ValueError('invalid shared navigation map: ' + str(path))
        self.current = event
        self.loaded = None
        self.publish('STARTING', event, 'loading map.pcd and ground.pcd')
        command = ['ros2', 'launch', 'p2p_move_base', 'x30_ig_loc_navigation.launch',
                   'map_pcd:=' + str(paths[0]), 'ground_pcd:=' + str(paths[1]),
                   'map_id:=' + event['map_id'], 'map_session_id:=' + event['session_id']]
        for key in ('use_sim_time', 'publish_base_to_lidar', 'start_rviz', 'cmd_vel_topic'):
            value = self.get_parameter(key).value
            command.append(key + ':=' + (str(value).lower() if isinstance(value, bool) else value))
        context = event.get('task_log_context')
        if context:
            env = dict(os.environ, PYTHONUNBUFFERED='1')
            self.process = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True,
                env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace', bufsize=1)
            self.console_thread = threading.Thread(target=self.capture_console,
                                                   args=(self.process, context), daemon=True)
            self.console_thread.start()
        else:
            self.process = subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True)
        deadline = time.monotonic() + 60
        while not self.loaded:
            desired = self.desired or {}
            if (self.stop_event.is_set() or desired.get('session_id') != event['session_id'] or
                    desired.get('state') != 'RUNNING'):
                return
            if self.process.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError('navigation failed to load the selected map')
            time.sleep(.05)
        self.publish('RUNNING', event, 'selected navigation map loaded')

    def capture_console(self, process, context):
        for line in process.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            if rclpy.ok():
                value = dict(plan_id=context['plan_id'], task_id=context['task_id'], kind='console',
                             component='navigation', wall_time=time.time(), data=line.rstrip('\n'))
                self.log_events.publish(String(data=json.dumps(value)))
        process.stdout.close()

    def run(self):
        heartbeat = time.monotonic()
        failed = None
        try:
            while not self.stop_event.wait(.1):
                event = self.desired
                if self.state == 'STOPPED' and time.monotonic() - heartbeat >= 1:
                    self.publish('STOPPED', event or {}, 'waiting for start_loc')
                    heartbeat = time.monotonic()
                if not event:
                    continue
                if self.process and time.monotonic() - self.localization_received > 3:
                    try:
                        self.stop_current(event)
                        self.publish('ERROR', event, 'localization controller heartbeat lost')
                    except Exception as exc:
                        self.publish('ERROR', event, str(exc))
                    failed = (event.get('state'), event.get('session_id'), event.get('stop_request_id'))
                    continue
                key = (event.get('state'), event.get('session_id'), event.get('stop_request_id'))
                if key == failed:
                    continue
                try:
                    if event.get('state') in ('STOPPING', 'STOPPED', 'ERROR'):
                        if self.process is not None or self.state != 'STOPPED':
                            self.stop_current(event)
                        elif event.get('session_id'):
                            self.publish('STOPPED', event)
                    elif event.get('state') == 'RUNNING':
                        if self.current is None or self.current['session_id'] != event['session_id']:
                            if self.process:
                                self.stop_current(self.current)
                            self.start(event)
                        elif self.process.poll() is not None:
                            raise RuntimeError('navigation launch exited')
                        elif self.loaded and time.monotonic() - heartbeat >= 1:
                            self.publish('RUNNING', event, 'selected navigation map loaded')
                            heartbeat = time.monotonic()
                except Exception as exc:
                    detail = str(exc)
                    if self.process is not None:
                        try:
                            stop_process(self.process)
                            self.process = None
                            self.current = None
                            self.loaded = None
                        except Exception as cleanup:
                            detail += '; cleanup: ' + str(cleanup)
                    self.publish('ERROR', event, detail)
                    failed = key
        finally:
            if self.process:
                stop_process(self.process)
            if self.console_thread:
                self.console_thread.join(timeout=2)

    def stop(self):
        self.stop_event.set()
        self.worker.join(timeout=20)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationControl()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
