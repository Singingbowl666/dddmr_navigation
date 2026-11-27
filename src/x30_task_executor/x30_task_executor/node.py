"""ROS2 file-driven sequential executor. All waiting deadlines use wall time."""
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import threading
import time
import uuid

from action_msgs.msg import GoalStatus
from dddmr_sys_core.action import PToPMoveBase
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .core import (GroundConfig, GroundMap, camera_target, compile_task, load_task,
                   normalized_quaternion, quaternion_from_yaw, wrap)
from .backend import BackendProtocol
from .map_session import MapSession
from .task_logging import TaskLogging


class Cancelled(Exception):
    pass


@dataclass
class Execution:
    identity: str
    task_file: str
    dry_run: bool
    cancel: threading.Event = field(default_factory=threading.Event)
    goal_handle: object = None
    goal_future: object = None
    camera_used: bool = False
    step: int = -1
    total: int = 0
    completed_subtasks: list = field(default_factory=list)
    completed_nodes: list = field(default_factory=list)
    task_started: bool = False
    request: dict = None
    task: dict = None
    map_epoch: object = None


class TaskExecutor(TaskLogging, MapSession, BackendProtocol, Node):
    def __init__(self, **kwargs):
        super().__init__('x30_task_executor', **kwargs)
        defaults = dict(task_file='', auto_start=True, dry_run=False, expected_map_id='', require_map_session=False,
                        global_frame='map', base_frame='base_link', ground_topic='/mapground',
                        navigation_action='/p2p_move_base', status_topic='/task_executor/status',
                        preview_topic='/task_executor/preview', continue_topic='/task_executor/continue',
                        dog_continue_topic='/dog/continue_exec', dog_status_topic='/dog/task_status',
                        backend_enabled=False, planned_task_topic='/dog/task_plan',
                        task_feedback_topic='/dog/task_req_fdb', task_execute_topic='/dog/task_exec',
                        unfinished_task_topic='/dog/unfinished_task_req',
                        capture_query_topic='/dog/continue_exec_query', capture_id_source='sub_task_id',
                        selfcheck_timeout=15.0, restart_on_task_plan=False, map_restart_timeout=120.0,
                        odometry_topic='/odom', odometry_timeout=2.0,
                        ptz_status_topic='/dog/ptz_status', ptz_status_timeout=3.0,
                        task_snapshot_dir='/tmp/x30_task_executor_tasks',
                        task_logging_enabled=False, task_log_timeout=15.0,
                        ptz_command_topic='/dog/ptz_cmd', ptz_result_topic='/dog/ptz_result',
                        ground_radius=0.6, body_height=0.5, ground_max_height_error=0.75,
                        ground_max_above_source=0.1, ground_height_weight=1.0,
                        ground_timeout=15.0, navigation_timeout=180.0, ptz_timeout=35.0,
                        signal_timeout=0.0, cancel_timeout=3.0,
                        ptz_pan_zero_deg=0.0, ptz_pan_sign=1.0, ptz_tilt_sign=1.0,
                        ptz_default_zoom=1.0)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}
        for name in ('ground_timeout', 'navigation_timeout', 'ptz_timeout', 'cancel_timeout',
                     'selfcheck_timeout', 'odometry_timeout', 'ptz_status_timeout', 'map_restart_timeout',
                     'task_log_timeout'):
            if not math.isfinite(self.cfg[name]) or self.cfg[name] <= 0:
                raise ValueError(name + ' must be positive and finite')
        if not math.isfinite(self.cfg['signal_timeout']) or self.cfg['signal_timeout'] < 0:
            raise ValueError('signal_timeout must be nonnegative and finite')
        if self.cfg['capture_id_source'] not in ('node_id', 'node_name', 'sub_task_id', 'sub_task_name'):
            raise ValueError('Invalid capture_id_source')
        if self.cfg['restart_on_task_plan'] and not self.cfg['require_map_session']:
            raise ValueError('restart_on_task_plan requires require_map_session')
        self.ground_config = GroundConfig(self.cfg['ground_radius'], self.cfg['body_height'],
                                         self.cfg['ground_max_height_error'], self.cfg['ground_max_above_source'],
                                         self.cfg['ground_height_weight'])
        # Validate static projection/calibration parameters before accepting work.
        GroundMap([[0., 0., 0.]], self.ground_config)
        camera_target(dict(type=3, cam_yaw_ref=0, cam_yaw_deg=0, cam_pitch_deg=0), 0.,
                      **self._camera_calibration())
        self.group = ReentrantCallbackGroup()
        self.lock = threading.RLock()
        self.active = None
        self.cancellation_unconfirmed = False
        self.worker = None
        self.ground = None
        self.waiting_signal = None
        self.ptz_results = []
        self.status_history = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, self.cfg['status_topic'], qos)
        self.preview_pub = self.create_publisher(String, self.cfg['preview_topic'], qos)
        self.ptz_pub = self.create_publisher(String, self.cfg['ptz_command_topic'], 10)
        self.dog_status_pub = self.create_publisher(String, self.cfg['dog_status_topic'], 10)
        self.ground_subscription = self.create_subscription(PointCloud2, self.cfg['ground_topic'], self._ground_cb, qos,
                                                            callback_group=self.group)
        self.create_subscription(String, self.cfg['ptz_result_topic'], self._ptz_result_cb, 20,
                                 callback_group=self.group)
        self.create_subscription(String, self.cfg['continue_topic'], self._continue_cb, 10,
                                 callback_group=self.group)
        self.create_subscription(Empty, self.cfg['dog_continue_topic'], self._dog_continue_cb, 1,
                                 callback_group=self.group)
        self.client = ActionClient(self, PToPMoveBase, self.cfg['navigation_action'],
                                   callback_group=self.group)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self._init_backend()
        self._init_map_session()
        self._init_task_logging()
        self.create_service(Trigger, '/task_executor/start', self._start_cb, callback_group=self.group)
        self.create_service(Trigger, '/task_executor/cancel', self._cancel_cb, callback_group=self.group)
        self.create_service(Trigger, '/task_executor/map_reset', self._map_reset_cb, callback_group=self.group)
        self.add_on_set_parameters_callback(self._parameter_cb)
        self._emit('IDLE', None, message='Waiting for /dog/task_plan' if self.cfg['backend_enabled'] else 'Ready to read task_file')
        self.auto_timer = self.create_timer(0.1, self._auto_start,
                                           clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _camera_calibration(self):
        return dict(pan_zero=self.cfg['ptz_pan_zero_deg'], pan_sign=self.cfg['ptz_pan_sign'],
                    tilt_sign=self.cfg['ptz_tilt_sign'], default_zoom=self.cfg['ptz_default_zoom'])

    def _parameter_cb(self, parameters):
        with self.lock:
            if self.active is not None or self.backend_preparing or self.prepared is not None:
                return SetParametersResult(successful=False, reason='Task is active or awaiting clearance; cannot change parameters')
            for param in parameters:
                if param.name not in ('task_file', 'dry_run', 'expected_map_id'):
                    return SetParametersResult(successful=False, reason='Restart to change this parameter')
                expected = bool if param.name == 'dry_run' else str
                if type(param.value) is not expected:
                    return SetParametersResult(successful=False, reason='Invalid parameter type')
        return SetParametersResult(successful=True)

    def _auto_start(self):
        self.auto_timer.cancel()
        if not self.cfg['backend_enabled'] and self.cfg['auto_start'] and self.get_parameter('task_file').value:
            self._begin()

    def _start_cb(self, request, response):
        response.success, response.message = self._begin()
        return response

    def _begin(self):
        with self.lock:
            if self.active is not None:
                return False, 'A task is already active'
            if self.cancellation_unconfirmed:
                return False, 'Previous navigation cancellation was not confirmed; check navigation before restarting the executor'
            if self.cfg['backend_enabled']:
                if self.backend_preparing or self.prepared is None:
                    return False, 'No self-checked task is ready for execution'
                prepared = self.prepared
                self.prepared = None
                ctx = Execution(uuid.uuid4().hex, prepared.task_file,
                                self.get_parameter('dry_run').value,
                                request=prepared.request, task=prepared.task)
            else:
                path = self.get_parameter('task_file').value
                if not path:
                    return False, 'Set task_file first'
                ctx = Execution(uuid.uuid4().hex, str(Path(path).expanduser().resolve()),
                                self.get_parameter('dry_run').value)
                self._begin_task_log(dict(plan_id=ctx.identity,
                    request=dict(taskId=Path(ctx.task_file).stem), task_file=ctx.task_file))
            ctx.map_epoch = self.map_epoch
            self.active = ctx
            self.worker = threading.Thread(target=self._run, args=(ctx,), daemon=True)
            self.worker.start()
        return True, ctx.identity

    def _cancel_cb(self, request, response):
        with self.lock:
            ctx = self.active
            if ctx is not None:
                ctx.cancel.set()
        response.success = ctx is not None
        response.message = 'Cancellation requested' if ctx else 'No active task'
        return response

    def _emit(self, state, ctx, **details):
        data = dict(state=state, wall_time=time.time(), **details)
        if ctx:
            data.update(execution_id=ctx.identity, task_file=ctx.task_file,
                        step_index=ctx.step, total_steps=ctx.total, dry_run=ctx.dry_run,
                        completed_subtasks=list(ctx.completed_subtasks),
                        completed_nodes=list(ctx.completed_nodes))
        with self.lock:
            if self.task_log_context:
                data.update(task_id=self.task_log_context['task_id'], plan_id=self.task_log_context['plan_id'])
                if self.task_log_ready and self.task_log_ready.get('log_dir'):
                    data['log_dir'] = self.task_log_ready['log_dir']
            self.status_history.append(data)
            self.status_history = self.status_history[-100:]
        if rclpy.ok(context=self.context):
            self._task_log_event('status', data)
            self.status_pub.publish(String(data=json.dumps(data, allow_nan=False)))
            step = ' [%d/%d]' % (ctx.step + 1, ctx.total) if ctx and ctx.step >= 0 else ''
            message = state + step + ' ' + str(details.get('message', details.get('label', '')))
            for key, unit in (('xy_error', 'm'), ('yaw_error', 'rad'), ('elapsed', 's')):
                if key in details:
                    message += ' %s=%.3f%s' % (key, details[key], unit)
            if 'navigation_state' in details:
                message += ' navigation_state=' + details['navigation_state']
            if 'action_status' in details:
                message += ' action_status=' + str(details['action_status'])
            if state in ('FAILED', 'CANCEL_UNCONFIRMED'):
                self.get_logger().error(message)
            else:
                self.get_logger().info(message)

    def _ground_cb(self, msg, source=None):
        try:
            if msg.header.frame_id != self.cfg['global_frame']:
                raise ValueError('Ground cloud frame must be ' + self.cfg['global_frame'])
            points = [(float(p[0]), float(p[1]), float(p[2]))
                      for p in read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)]
            ground = GroundMap(points, self.ground_config)
            with self.lock:
                if self.cfg['require_map_session']:
                    if not source:
                        return  # The shared /mapground may contain an old latched sample.
                    self.ground_candidates[source] = ground
                    while len(self.ground_candidates) > 4:
                        self.ground_candidates.pop(next(iter(self.ground_candidates)))
                    if not self._map_session_error() and source == self.navigation_map.get('ground_topic'):
                        self.ground = ground
                else:
                    self.ground = ground
        except (ValueError, TypeError, KeyError) as error:
            # Do not retain an older usable map after an empty/invalid update.
            with self.lock:
                self.ground = None
            self.get_logger().error('Ground cloud rejected: ' + str(error))

    def _ptz_result_cb(self, msg):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict):
                return
            with self.lock:
                self.ptz_results.append((time.monotonic(), value))
                self.ptz_results = self.ptz_results[-100:]
        except (ValueError, TypeError):
            return

    def _continue_cb(self, msg):
        try:
            data = json.loads(msg.data)
            with self.lock:
                if (self.waiting_signal is not None and isinstance(data, dict) and
                        data.get('wait_id') == self.waiting_signal[1] and
                        data.get('execution_id', self.waiting_signal[0].identity) == self.waiting_signal[0].identity):
                    self.waiting_signal[2].set()
        except (ValueError, TypeError):
            return

    def _check(self, ctx):
        if ctx.cancel.is_set() or not rclpy.ok(context=self.context):
            raise Cancelled()
        if self.cfg['require_map_session'] and getattr(ctx, 'map_epoch', self.map_epoch) != self.map_epoch:
            raise Cancelled('Map session changed')
        if self.cfg['require_map_session'] and getattr(ctx, 'task_started', False):
            error = self._map_session_error()
            if error:
                raise Cancelled(error)

    def _dog_continue_cb(self, msg):
        # The documented Empty wire protocol has no token. Ignore messages
        # outside the current waiting window; never save a permit for later.
        with self.lock:
            waiting = self.waiting_signal
            if waiting is not None and self.active is waiting[0] and not waiting[0].cancel.is_set():
                waiting[2].set()

    def _wait_future(self, future, ctx, deadline):
        while not future.done():
            self._check(ctx)
            if time.monotonic() >= deadline:
                raise TimeoutError('ROS action request timed out')
            time.sleep(0.02)
        self._check(ctx)
        return future.result()

    def _pose(self):
        transform = self.tf.lookup_transform(self.cfg['global_frame'], self.cfg['base_frame'], rclpy.time.Time())
        p, q = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return [p.x, p.y, p.z], yaw

    def _navigate(self, ctx, data, label):
        deadline = time.monotonic() + self.cfg['navigation_timeout']
        while not self.client.server_is_ready():
            self._check(ctx)
            if time.monotonic() >= deadline:
                raise TimeoutError('DDDMR navigation action is unavailable')
            time.sleep(0.05)
        goal = PToPMoveBase.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.cfg['global_frame']
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = data['position']
        q = normalized_quaternion(data['q']) if 'q' in data else quaternion_from_yaw(data['yaw'])
        pose.pose.orientation.w, pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z = q
        goal.target_pose = pose
        self._emit('NAVIGATING', ctx, label=label, position=data['position'], q=q, yaw=data['yaw'])
        started = time.monotonic()
        last_report = [0.]
        latest_feedback = {}

        def feedback_callback(message):
            feedback = message.feedback
            transform = feedback.base_position
            # Report errors only when the feedback uses the goal's map frame.
            if transform.header.frame_id != self.cfg['global_frame']:
                return
            p, q = transform.transform.translation, transform.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            values = dict(position=[p.x, p.y, p.z],
                          xy_error=math.hypot(p.x - data['position'][0], p.y - data['position'][1]),
                          yaw_error=wrap(yaw - data['yaw']), navigation_state=feedback.current_decision)
            with self.lock:
                latest_feedback.update(values)
                active = self.active is ctx and not ctx.cancel.is_set()
            now = time.monotonic()
            if active and now - last_report[0] >= 2.:
                last_report[0] = now
                self._emit('NAV_PROGRESS', ctx, label=label, elapsed=now - started, **values)

        sent = self.client.send_goal_async(goal, feedback_callback=feedback_callback)
        with self.lock:
            ctx.goal_future = sent

        def late_response(future):
            try:
                handle = future.result()
                with self.lock:
                    if handle.accepted:
                        ctx.goal_handle = handle
                    stale = self.active is not ctx or ctx.cancel.is_set()
                if handle.accepted and stale:
                    handle.cancel_goal_async()
            except Exception as error:
                self.get_logger().error('Goal response failed: ' + str(error))
        sent.add_done_callback(late_response)
        handle = self._wait_future(sent, ctx, deadline)
        if not handle.accepted:
            raise RuntimeError('Navigation goal rejected: ' + label)
        with self.lock:
            ctx.goal_handle = handle
        self._emit('NAV_ACCEPTED', ctx, label=label)
        result = self._wait_future(handle.get_result_async(), ctx, deadline)
        with self.lock:
            ctx.goal_handle = None
            ctx.goal_future = None
        # DDDMR currently succeeds with a default payload status=0. Use the
        # actual action terminal status, not payload status==1 alone.
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.status == 2:
            raise RuntimeError('Navigation failed: %s (action status %s)' % (label, result.status))
        with self.lock:
            arrival = dict(latest_feedback)
        self._emit('NAV_REACHED', ctx, label=label, action_status=result.status,
                   elapsed=time.monotonic() - started, **arrival)

    def _camera(self, ctx, action, label):
        robot_yaw = self._pose()[1] if action['cam_yaw_ref'] == 1 else 0.0
        target = camera_target(action, robot_yaw, **self._camera_calibration())
        deadline = time.monotonic() + self.cfg['ptz_timeout']
        while self.ptz_pub.get_subscription_count() == 0:
            self._check(ctx)
            if time.monotonic() >= deadline:
                raise TimeoutError('PTZ command subscriber is unavailable')
            time.sleep(0.05)
        started = time.monotonic()
        ctx.camera_used = True
        self.ptz_pub.publish(String(data=json.dumps(dict(type='GOTO', data=dict(target, timeout=self.cfg['ptz_timeout'])))))
        if not action.get('need_wait', True):
            return
        self._emit('WAITING_FOR_PTZ', ctx, label=label, target=target)
        while True:
            self._check(ctx)
            with self.lock:
                replies = [value for stamp, value in self.ptz_results if stamp >= started]
            for value in replies:
                candidate = value.get('target')
                if not isinstance(candidate, dict):
                    continue
                try:
                    pan_delta = abs((float(candidate['pan']) - target['pan'] + 180) % 360 - 180)
                    matches = pan_delta <= 0.1 and abs(float(candidate['tilt']) - target['tilt']) <= 0.1
                    matches = matches and abs(float(candidate['zoom']) - target['zoom']) <= 0.1
                except (KeyError, ValueError, TypeError):
                    continue
                if not matches:
                    continue
                if value.get('state') == 'OK':
                    return
                if value.get('state') in ('ERROR', 'TIMEOUT', 'PREEMPTED'):
                    raise RuntimeError('PTZ failed: ' + json.dumps(value))
            if time.monotonic() >= deadline:
                raise TimeoutError('No matching PTZ arrival result')
            time.sleep(0.02)

    def _action(self, ctx, data, label, ground):
        action = data['action']
        kind = action['type']
        if kind == 0:
            pos, _ = self._pose()
            yaw = action['yaw'] + (data['path_yaw'] if action['yaw_ref'] == 0 else 0.)
            self._navigate(ctx, dict(position=ground.project(pos), yaw=wrap(yaw)), label)
        elif kind == 1:
            self._emit('WAITING', ctx, label=label, duration=action['duration'])
            deadline = time.monotonic() + action['duration']
            while time.monotonic() < deadline:
                self._check(ctx)
                time.sleep(min(0.02, max(0., deadline - time.monotonic())))
        elif kind == 2:
            token, event = uuid.uuid4().hex, threading.Event()
            with self.lock:
                self.waiting_signal = (ctx, token, event)
            try:
                self._emit('WAITING_FOR_SIGNAL', ctx, label=label, wait_id=token, note=action.get('note', ''))
                self.capture_pub.publish(String(data=self._capture_identity(data, label)))
                deadline = time.monotonic() + self.cfg['signal_timeout']
                while not event.wait(0.02):
                    self._check(ctx)
                    if self.cfg['signal_timeout'] > 0 and time.monotonic() >= deadline:
                        raise TimeoutError('Continue signal timed out')
                self._check(ctx)
            finally:
                with self.lock:
                    self.waiting_signal = None
        elif kind == 3:
            self._camera(ctx, action, label)

    def _capture_identity(self, data, label):
        source = self.cfg['capture_id_source']
        if source == 'node_name':
            value = data.get('point', {}).get('name') or data.get('node_id')
        elif source == 'sub_task_name':
            value = data.get('sub_task', {}).get('name') or data.get('sub_task_id')
        else:
            value = data.get(source)
        identity = value or data.get('node_id') or data.get('sub_task_id') or label
        if not isinstance(identity, str) or not identity:
            raise ValueError('Capture identity must be a nonempty string')
        return identity

    def _stop_owned_commands(self, ctx):
        with self.lock:
            handle = ctx.goal_handle
            pending = ctx.goal_future
        confirmed = True
        deadline = time.monotonic() + self.cfg['cancel_timeout']
        if handle is None and pending is not None:
            while not pending.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if not pending.done():
                confirmed = False
            else:
                try:
                    handle = pending.result()
                    if not handle.accepted:
                        handle = None
                except Exception:
                    handle = None
        if handle is not None:
            try:
                terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
                if handle.status not in terminal:
                    future = handle.cancel_goal_async()
                    while not future.done() and time.monotonic() < deadline:
                        time.sleep(0.02)
                    confirmed = (future.done() and bool(future.result().goals_canceling)) or handle.status in terminal
            except Exception as error:
                confirmed = False
                self.get_logger().error('Navigation cancellation failed: ' + str(error))
        if ctx.camera_used and rclpy.ok(context=self.context):
            self.ptz_pub.publish(String(data=json.dumps(dict(type='STOP'))))
        if not confirmed:
            with self.lock:
                self.cancellation_unconfirmed = True
        return confirmed

    def _prepare_task(self, task, ctx):
        expected_map = self.get_parameter('expected_map_id').value
        if expected_map and task.get('map_id') != expected_map:
            raise ValueError('Task map_id does not match expected_map_id')
        deadline = time.monotonic() + self.cfg['ground_timeout']
        while True:
            self._check(ctx)
            with self.lock:
                ground = self.ground
                session_error = self._map_session_error(task)
            if session_error and self.localization_map and task.get('map_id') != self.localization_map.get('map_id'):
                raise ValueError(session_error)
            if session_error:
                ground = None
            if ground is not None:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(session_error or ('No valid ground cloud on ' + self.cfg['ground_topic']))
            time.sleep(0.05)
        steps = compile_task(task, ground)
        for step in steps:
            if step.kind == 'action' and step.data['action']['type'] == 3:
                camera_target(step.data['action'], 0., **self._camera_calibration())
            if step.kind == 'action' and step.data['action']['type'] == 2:
                self._capture_identity(step.data, step.label)
        return ground, steps

    def _run(self, ctx):
        try:
            if ctx.request is None:
                self._wait_task_log()
            self._emit('PREPARING', ctx)
            task = ctx.task if ctx.task is not None else load_task(ctx.task_file)
            if ctx.request is None:
                self._task_log_event('task', task)
            ground, steps = self._prepare_task(task, ctx)
            if ctx.request is not None:
                self._check_backend_interfaces(ctx, steps)
            ctx.total = len(steps)
            preview = dict(execution_id=ctx.identity, task_file=ctx.task_file, map_id=task['map_id'],
                           frame_id=self.cfg['global_frame'], steps=[s.to_dict() for s in steps])
            self.preview_pub.publish(String(data=json.dumps(preview, allow_nan=False)))
            if not ctx.dry_run:
                self.dog_status_pub.publish(String(data='task start'))
                ctx.task_started = True
                self._task_log_event('task_status', dict(state='task start', execution_id=ctx.identity))
                for index, step in enumerate(steps):
                    self._check(ctx)
                    ctx.step = index
                    self._emit('RUNNING', ctx, label=step.label, kind=step.kind)
                    if step.kind == 'navigate':
                        self._navigate(ctx, step.data, step.label)
                    else:
                        self._action(ctx, step.data, step.label, ground)
                        if step.data.get('sub_task_final'):
                            ctx.completed_subtasks.append(step.data['sub_task_id'])
                            self._emit('SUBTASK_COMPLETED', ctx,
                                       label=step.data['sub_task_id'], node_id=step.data['node_id'])
                    if step.data.get('node_final') and step.data['node_id'] not in ctx.completed_nodes:
                        ctx.completed_nodes.append(step.data['node_id'])
                        self._emit('NODE_COMPLETED', ctx, label=step.data['node_id'])
            self._check(ctx)
            self._emit('SUCCEEDED', ctx, message='Preview complete' if ctx.dry_run else 'Task complete')
        except Cancelled:
            confirmed = self._stop_owned_commands(ctx)
            self._publish_unfinished(ctx)
            self._emit('CANCELED' if confirmed else 'CANCEL_UNCONFIRMED', ctx,
                       navigation_cancel_confirmed=confirmed)
        except Exception as error:
            # Mark pending late goal responses stale before asynchronous cleanup.
            ctx.cancel.set()
            confirmed = self._stop_owned_commands(ctx)
            self._publish_unfinished(ctx)
            self._emit('FAILED', ctx, message=str(error), navigation_cancel_confirmed=confirmed)
        finally:
            with self.lock:
                try:
                    if ctx.task_started and rclpy.ok(context=self.context):
                        self.dog_status_pub.publish(String(data='task end'))
                        self._stop_task_map()
                        self._task_log_event('task_status', dict(state='task end', execution_id=ctx.identity))
                finally:
                    # Navigation's reset acknowledgment needs active=None;
                    # release it even if publication fails during shutdown.
                    if self.active is ctx:
                        self.active = None
                    self.waiting_signal = None

    def stop(self):
        self.backend_stop.set()
        with self.lock:
            if self.active:
                self.active.cancel.set()
            worker = self.worker
        if worker and worker is not threading.current_thread():
            worker.join(timeout=self.cfg['cancel_timeout'] + 2.)
        if self.backend_worker and self.backend_worker is not threading.current_thread():
            self.backend_worker.join(timeout=1.)


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = TaskExecutor()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.stop()
            executor.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
