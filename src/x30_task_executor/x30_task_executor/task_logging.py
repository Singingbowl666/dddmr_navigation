"""Forward task-scoped ROS2 logs to the ROS1 host's persistent log collector."""
import json
import time

from rcl_interfaces.msg import Log
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class TaskLogging:
    def _init_task_logging(self):
        self.task_log_context = None
        self.task_log_begin = None
        self.task_log_ready = None
        if not self.cfg['task_logging_enabled']:
            return
        self.task_log_pub = self.create_publisher(String, '/task_executor/log_events', 1000)
        self.create_subscription(String, '/task_executor/log_ready', self._task_log_ack, 10,
                                 callback_group=self.group)
        self.create_subscription(Log, '/rosout', self._task_rosout,
                                 QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT),
                                 callback_group=self.group)
        self.task_log_timer = self.create_timer(.5, self._retry_task_log,
            clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _begin_task_log(self, plan):
        if not self.cfg['task_logging_enabled']:
            return
        from .backend import request_payload
        try:
            task_id = request_payload(plan.get('request', {})).get('taskId')
        except (ValueError, TypeError, AttributeError):
            task_id = None
        self.task_log_context = dict(plan_id=plan['plan_id'],
                                     task_id=task_id if isinstance(task_id, str) and task_id else plan['plan_id'])
        self.task_log_ready = None
        # Keep malformed numeric input reviewable without bypassing task validation.
        logged = json.loads(json.dumps(plan), parse_constant=lambda value: '<non-finite:' + value + '>')
        self.task_log_begin = dict(self.task_log_context, kind='begin', plan=logged, wall_time=time.time())
        self._retry_task_log()

    def _retry_task_log(self):
        with self.lock:
            if self.task_log_begin and not self.task_log_ready:
                self.task_log_pub.publish(String(data=json.dumps(self.task_log_begin, allow_nan=False)))

    def _task_log_ack(self, message):
        try:
            value = json.loads(message.data)
        except (ValueError, TypeError):
            return
        with self.lock:
            if (self.task_log_context and isinstance(value, dict) and
                    value.get('plan_id') == self.task_log_context['plan_id']):
                self.task_log_ready = value

    def _wait_task_log(self):
        if not self.cfg['task_logging_enabled']:
            return
        deadline = time.monotonic() + self.cfg['task_log_timeout']
        while not self.backend_stop.is_set():
            with self.lock:
                ready = self.task_log_ready
            if ready:
                if ready.get('success') is not True:
                    raise RuntimeError('Task log collector: ' + str(ready.get('error', 'cannot open logs')))
                return
            if time.monotonic() >= deadline:
                raise TimeoutError('Task log collector unavailable on /task_executor/log_ready')
            self.backend_stop.wait(.05)
        raise RuntimeError('Executor stopped while opening task logs')

    def _task_log_event(self, kind, data, component='task_executor'):
        with self.lock:
            if not self.task_log_context:
                return
            value = dict(self.task_log_context, kind=kind, component=component,
                         wall_time=time.time(), data=data)
            try:
                self.task_log_pub.publish(String(data=json.dumps(value, allow_nan=False)))
            except Exception:
                # Logging during ROS shutdown must not prevent goal cleanup or stop_loc.
                # Avoid logging this through /rosout, which is itself relayed here.
                return

    def _task_rosout(self, message):
        name = message.name
        if name == self.get_logger().name or name.startswith(self.get_logger().name + '.'):
            component = 'task_executor'
        elif name.startswith(('p2p', 'global_planner', 'perception_3d', 'mcl_3dl', 'pcl_publisher',
                              'x30_navigation_control', 'rviz2', 'clicked2goal',
                              'map_to_odom_dddmr', 'base_to_lidar_dddmr')):
            component = 'navigation'
        else:
            return
        self._task_log_event('rosout', dict(name=name, level=message.level, message=message.msg,
            ros_stamp=dict(sec=message.stamp.sec, nanosec=message.stamp.nanosec),
            file=message.file, function=message.function, line=message.line), component)
