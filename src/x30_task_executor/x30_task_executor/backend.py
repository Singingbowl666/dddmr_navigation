"""Documented dog task handshake; request generation never starts robot motion."""
import copy
from dataclasses import dataclass
import json
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import uuid
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, String


def request_payload(request):
    if 'command' in request:
        if request.get('command') != 'device.task.issue.route' or request.get('type') != 'REQUEST':
            raise ValueError('Expected REQUEST device.task.issue.route')
        payload = request.get('data')
        if not isinstance(payload, dict):
            raise ValueError('Route payload must be an object')
        return payload
    return request


def request_seq_type(request):
    payload = request_payload(request)
    if 'command' in request or payload.get('type') is None:
        return 'subtask'
    if 'task_seq_type' in payload:
        kind = payload['task_seq_type']
        if kind not in ('node', 'subtask'):
            raise ValueError('task_seq_type must be node or subtask')
        return kind
    nodes = {n.get('id') for n in payload.get('data', {}).get('nodes', []) if isinstance(n, dict)}
    seqs = payload.get('task_seqs', [])
    return 'node' if seqs and all(s in nodes for s in seqs) else 'subtask'


def parse_request(text):
    def invalid_constant(value):
        raise ValueError('Non-finite JSON number: ' + value)
    request = json.loads(text, parse_constant=invalid_constant)
    if not isinstance(request, dict):
        raise ValueError('Task request must be an object')
    payload = request_payload(request)
    business = 'command' in request or payload.get('type') is None
    if not business and payload.get('type') not in ('for task', 'for charge'):
        raise ValueError('Expected route payload or legacy task_gen request')
    if not isinstance(payload.get('data'), dict):
        raise ValueError('Task request requires data_gen graph in data')
    if business or payload['type'] == 'for task':
        seqs = payload.get('task_seqs')
        if not isinstance(seqs, list) or any(not isinstance(s, str) or not s for s in seqs):
            raise ValueError('task_seqs must be a list of nonempty IDs')
        request_seq_type(request)
    return request


def unfinished_request(request, completed, completed_nodes=None):
    result = copy.deepcopy(request)
    payload = request_payload(result)
    remaining = list(payload.get('task_seqs', []))
    if request_seq_type(request) == 'node':
        finished = set(completed if completed_nodes is None else completed_nodes)
        remaining = [identity for identity in remaining if identity not in finished]
    else:
        for identity in completed:
            if identity in remaining:
                remaining.remove(identity)
    payload['task_seqs'] = remaining
    return result


@dataclass
class PreparedTask:
    identity: str
    request: dict
    task: dict
    task_file: str


class BackendProtocol:
    def _init_backend(self):
        self.prepared = None
        self.backend_preparing = False
        self.backend_worker = None
        self.backend_stop = threading.Event()
        self.seen_plans = deque(maxlen=128)
        self.latest_odom = None
        self.latest_ptz_status = None
        self.capture_pub = self.create_publisher(String, self.cfg['capture_query_topic'], 10)
        if not self.cfg['backend_enabled']:
            return
        self.feedback_pub = self.create_publisher(String, self.cfg['task_feedback_topic'], 10)
        self.unfinished_pub = self.create_publisher(String, self.cfg['unfinished_task_topic'], 10)
        self.create_subscription(Empty, self.cfg['task_execute_topic'], self._task_execute_cb, 1,
                                 callback_group=self.group)
        self.create_subscription(String, self.cfg['planned_task_topic'], self._planned_task_cb, 10,
                                 callback_group=self.group)
        self.create_subscription(Odometry, self.cfg['odometry_topic'], self._backend_odom_cb,
                                 qos_profile_sensor_data, callback_group=self.group)
        self.create_subscription(String, self.cfg['ptz_status_topic'], self._backend_ptz_cb, 10,
                                 callback_group=self.group)

    def _backend_odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        valid = all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        valid = valid and .5 < q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1.5
        with self.lock:
            self.latest_odom = (time.monotonic(), msg) if valid else None

    def _backend_ptz_cb(self, msg):
        try:
            status = json.loads(msg.data)
            valid = isinstance(status, dict) and status.get('available') is True
            valid = valid and all(type(status.get(k)) in (int, float) and math.isfinite(status[k])
                                  for k in ('pan', 'tilt', 'zoom'))
        except (ValueError, TypeError):
            valid = False
        with self.lock:
            self.latest_ptz_status = (time.monotonic(), status) if valid else None

    def _task_feedback(self, text):
        if not self.backend_stop.is_set() and rclpy.ok(context=self.context):
            self.feedback_pub.publish(String(data=text))

    def _planned_task_cb(self, msg):
        with self.lock:
            try:
                plan = json.loads(msg.data)
                if not isinstance(plan, dict) or not isinstance(plan.get('plan_id'), str) or not plan['plan_id']:
                    raise ValueError('Planned task requires plan_id')
                if plan['plan_id'] in self.seen_plans:
                    return
                self.seen_plans.append(plan['plan_id'])
            except (ValueError, TypeError) as error:
                self.prepared = None
                self._task_feedback('Invalid planned task: ' + str(error))
                return
            if self.active is not None or self.backend_preparing:
                self._task_feedback('Task executor busy')
                return
            if self.cancellation_unconfirmed:
                self._task_feedback('Previous navigation cancellation was not confirmed')
                return
            # A new request invalidates any old clearance, including malformed input.
            self.prepared = None
            self._begin_task_log(plan)
            try:
                if plan.get('success') is not True:
                    raise ValueError('Task generation failed: ' + str(plan.get('err_msg', 'unknown error')))
                request = parse_request(json.dumps(plan.get('request')))
                if not isinstance(plan.get('task'), dict):
                    raise ValueError('Planner returned no task object')
            except (ValueError, TypeError) as error:
                self._task_feedback('Invalid task request: ' + str(error))
                self._emit('PRECHECK_FAILED', None, message=str(error))
                return
            self.backend_preparing = True
            self.backend_worker = threading.Thread(target=self._prepare_backend,
                                                   args=(request, plan['task'], plan['plan_id']), daemon=True)
            self.backend_worker.start()

    def _interface_error(self, steps):
        session_error = self._map_session_error()
        if session_error:
            return session_error
        with self.lock:
            odom, ptz = self.latest_odom, self.latest_ptz_status
        now = time.monotonic()
        if odom is None or now - odom[0] > self.cfg['odometry_timeout']:
            return 'Odometry unavailable or stale: ' + self.cfg['odometry_topic']
        if odom[1].child_frame_id != self.cfg['base_frame']:
            return 'Odometry child frame is not ' + self.cfg['base_frame']
        try:
            pos, yaw = self._pose()
            if not all(math.isfinite(v) for v in (*pos, yaw)):
                return 'Localization transform is not finite'
            transform = self.tf.lookup_transform(self.cfg['global_frame'], self.cfg['base_frame'], rclpy.time.Time())
            stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
            odom_stamp = odom[1].header.stamp.sec + odom[1].header.stamp.nanosec * 1e-9
            if abs(stamp - odom_stamp) > self.cfg['odometry_timeout']:
                return 'Localization transform is stale relative to odometry'
        except Exception as error:
            return 'Localization transform unavailable: ' + str(error)
        if not self.client.server_is_ready():
            return 'DDDMR navigation action is unavailable'
        needs_camera = any(s.kind == 'action' and s.data['action']['type'] == 3 for s in steps)
        if needs_camera:
            if self.ptz_pub.get_subscription_count() == 0:
                return 'PTZ command subscriber is unavailable'
            if ptz is None or now - ptz[0] > self.cfg['ptz_status_timeout']:
                return 'PTZ feedback unavailable or stale'
        return ''

    def _check_backend_interfaces(self, ctx, steps):
        deadline = time.monotonic() + self.cfg['selfcheck_timeout']
        last_report = 0.
        while True:
            self._check(ctx)
            error = self._interface_error(steps)
            if not error:
                return
            now = time.monotonic()
            if now >= deadline:
                raise RuntimeError(error)
            if now - last_report >= 2.:
                self._emit('PRECHECK_WAIT', None, message=error)
                last_report = now
            time.sleep(.05)

    def _prepare_backend(self, request, task, identity):
        try:
            self._wait_task_log()
            self._emit('PRECHECKING', None, request_id=identity)
            self._check_request_map(request, task)
            if self.cfg['restart_on_task_plan']:
                self._restart_task_map(request, task)
            # Intentional restart changes map_epoch; bind preparation to the new session.
            ctx = SimpleNamespace(cancel=self.backend_stop, map_epoch=self.map_epoch)
            _, steps = self._prepare_task(task, ctx)
            self._check_backend_interfaces(ctx, steps)
            folder = Path(self.cfg['task_snapshot_dir']).expanduser()
            folder.mkdir(parents=True, exist_ok=True)
            # Keep transport plan IDs opaque; never use a received string as a path.
            path = folder / (uuid.uuid4().hex + '.json')
            path.write_text(json.dumps(dict(success=True, task=task), indent=2, allow_nan=False), encoding='utf-8')
            path.with_suffix('.request.json').write_text(json.dumps(request, indent=2, allow_nan=False), encoding='utf-8')
            with self.lock:
                self._check(ctx)
                self.prepared = PreparedTask(identity, request, task, str(path.resolve()))
                self._emit('READY', None, request_id=identity, task_file=str(path), message='Self-check passed; waiting for /dog/task_exec')
                self._task_feedback('success')
                self.backend_preparing = False
        except Exception as error:
            with self.lock:
                self.prepared = None
                self.backend_preparing = False
            if not self.backend_stop.is_set():
                self._emit('PRECHECK_FAILED', None, message=str(error), request_id=identity)
                self._task_feedback(str(error))

    def _task_execute_cb(self, msg):
        success, message = self._begin()
        if not success:
            self._emit('EXECUTE_IGNORED', None, message=message)

    def _publish_unfinished(self, ctx):
        if ctx.request is not None:
            payload = unfinished_request(ctx.request, ctx.completed_subtasks, ctx.completed_nodes)
            serialized = json.dumps(payload, allow_nan=False)
            try:
                Path(ctx.task_file).with_suffix('.unfinished.json').write_text(serialized, encoding='utf-8')
            except OSError as error:
                self.get_logger().error('Cannot save unfinished task: ' + str(error))
            if rclpy.ok(context=self.context):
                self.unfinished_pub.publish(String(data=serialized))
