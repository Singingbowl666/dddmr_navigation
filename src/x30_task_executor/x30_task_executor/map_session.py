"""Bind task execution and ground samples to the selected localization map."""
import json
import re
import time

from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2

from .core import normalized_quaternion, position


class MapSession:
    def _init_map_session(self):
        self.map_epoch = 0
        self.localization_map = None
        self.navigation_map = None
        self.navigation_received = 0.
        self.localization_received = 0.
        self.ground_candidates = {}
        self.session_ground_subscription = None
        self.selected_ground_topic = ''
        self.map_restarting = False
        self.localization_command_pub = self.create_publisher(Odometry, '/dog/need_odom', 10)
        if not self.cfg['require_map_session']:
            return
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/dog/localization_status',
                                 lambda m: self._map_status(m, False), 10, callback_group=self.group)
        self.create_subscription(String, '/dog/navigation_status',
                                 lambda m: self._map_status(m, True), qos, callback_group=self.group)

    def _map_status(self, message, navigation):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                return
        except (ValueError, TypeError):
            return
        with self.lock:
            previous = self.navigation_map if navigation else self.localization_map
            changed = previous is None or any(previous.get(k) != value.get(k)
                                               for k in ('session_id', 'state', 'map_id'))
            if navigation:
                self.navigation_map = value
                self.navigation_received = time.monotonic()
            else:
                self.localization_map = value
                self.localization_received = time.monotonic()
            if changed:
                self.map_epoch += 1
                self.prepared = None
                if self.active:
                    self.active.cancel.set()
            if self._map_session_error():
                self.ground = None
            else:
                topic = self.navigation_map['ground_topic']
                if self.selected_ground_topic != topic:
                    if self.session_ground_subscription:
                        self.destroy_subscription(self.session_ground_subscription)
                    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                    self.selected_ground_topic = topic
                    self.session_ground_subscription = self.create_subscription(
                        PointCloud2,
                        topic, lambda message, source=topic: self._ground_cb(message, source),
                        qos, callback_group=self.group)
                self.ground = self.ground_candidates.get(topic)

    def _map_session_error(self, task=None):
        if not self.cfg['require_map_session']:
            return ''
        loc, nav = self.localization_map or {}, self.navigation_map or {}
        if loc.get('state') != 'RUNNING' or nav.get('state') != 'RUNNING':
            return 'Localization/navigation map session is not RUNNING'
        if (not loc.get('session_id') or loc['session_id'] != nav.get('session_id') or
                not loc.get('map_id') or loc['map_id'] != nav.get('map_id')):
            return 'Localization and navigation map IDs/sessions do not match'
        if time.monotonic() - min(self.navigation_received, self.localization_received) > 3.:
            return 'Navigation map controller status is stale'
        if nav.get('ground_topic') != '/navigation_maps/s' + loc['session_id'] + '/ground':
            return 'Navigation ground topic does not match map session'
        if task is not None and task.get('map_id') != loc['map_id']:
            return 'Task map_id %r does not match active map %r' % (task.get('map_id'), loc['map_id'])
        return ''

    def _check_request_map(self, request, task):
        if not self.cfg['require_map_session']:
            return
        from .backend import request_payload
        payload = request_payload(request)
        for name, identity in (('deviceMapId', payload.get('deviceMapId')),
                               ('graph.map_id', payload.get('data', {}).get('map_id'))):
            if identity is not None and identity != task.get('map_id'):
                raise ValueError('%s %r does not match planned map %r' %
                                 (name, identity, task.get('map_id')))

    def _task_map_start(self, request, task):
        from .backend import request_payload
        payload = request_payload(request)
        map_id = task.get('map_id')
        if not isinstance(map_id, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}', map_id):
            raise ValueError('Invalid task map_id')
        expected = self.get_parameter('expected_map_id').value
        if expected and map_id != expected:
            raise ValueError('Task map_id does not match expected_map_id')
        identity = payload.get('start_leaf_id')
        leaves = payload['data'].get('leaves', [])
        matches = [leaf for leaf in leaves if isinstance(leaf, dict) and leaf.get('id') == identity]
        if not isinstance(identity, str) or not identity or len(matches) != 1:
            raise ValueError('start_leaf_id must identify one charging-station leaf')
        leaf = matches[0]
        xyz = position(leaf.get('pos'), 'Start leaf pos')
        w, x, y, z = normalized_quaternion(leaf.get('q'), 'Start leaf q')
        message = Odometry()
        message.header.frame_id = 'start_loc'
        message.child_frame_id = map_id
        p, q = message.pose.pose.position, message.pose.pose.orientation
        p.x, p.y, p.z = xyz
        q.w, q.x, q.y, q.z = w, x, y, z
        return message

    def _wait_map_restart(self, predicate, since, deadline, label):
        while not self.backend_stop.is_set():
            with self.lock:
                loc, nav = self.localization_map or {}, self.navigation_map or {}
                loc_time, nav_time = self.localization_received, self.navigation_received
                for state, received in ((loc, loc_time), (nav, nav_time)):
                    if received >= since and (state.get('state') == 'ERROR' or
                                              state.get('command_accepted') is False):
                        raise RuntimeError(label + ': ' + str(state.get('detail', 'controller error')))
                if loc_time >= since and nav_time >= since and predicate(loc, nav):
                    return
            if time.monotonic() >= deadline:
                raise TimeoutError(label + ' timed out')
            self.backend_stop.wait(.05)
        raise RuntimeError('Executor stopped during map restart')

    def _restart_task_map(self, request, task):
        from .backend import request_payload
        # Validate the map and full body pose before stopping the current session.
        start = self._task_map_start(request, task)
        deadline = time.monotonic() + self.cfg['map_restart_timeout']
        while self.localization_command_pub.get_subscription_count() == 0:
            if self.backend_stop.wait(.05):
                raise RuntimeError('Executor stopped during map restart')
            if time.monotonic() >= deadline:
                raise TimeoutError('No localization controller on /dog/need_odom')
        with self.lock:
            old_session = (self.localization_map or {}).get('session_id')
            self.map_restarting = True
        try:
            self._emit('MAP_STOPPING', None, map_id=start.child_frame_id)
            stop = Odometry()
            stop.header.frame_id = 'stop_loc'
            stop.header.stamp = self.get_clock().now().to_msg()
            sent = time.monotonic()
            self.localization_command_pub.publish(stop)
            self._wait_map_restart(lambda loc, nav: loc.get('state') == nav.get('state') == 'STOPPED',
                                   sent, deadline, 'Stopping localization/navigation')
            with self.lock:
                self.ground = None
                self.ground_candidates.clear()
                self.latest_odom = None
                self.tf.clear()
            self._emit('MAP_STARTING', None, map_id=start.child_frame_id,
                       start_leaf_id=request_payload(request)['start_leaf_id'])
            start.header.stamp = self.get_clock().now().to_msg()
            sent = time.monotonic()
            self.localization_command_pub.publish(start)

            def running(loc, nav):
                return (loc.get('map_id') == nav.get('map_id') == start.child_frame_id and
                        loc.get('session_id') and loc['session_id'] != old_session and
                        not self._map_session_error(task))

            self._wait_map_restart(running, sent, deadline, 'Starting task localization/navigation')
            with self.lock:
                self.latest_odom = None  # Require odometry received after the new map is ready.
            self._emit('MAP_READY', None, map_id=start.child_frame_id,
                       session_id=self.localization_map['session_id'])
        finally:
            with self.lock:
                self.map_restarting = False

    def _stop_task_map(self):
        command = Odometry()
        command.header.frame_id = 'stop_loc'
        command.header.stamp = self.get_clock().now().to_msg()
        self.localization_command_pub.publish(command)

    def _map_reset_cb(self, request, response):
        with self.lock:
            self.map_epoch += 1
            self.prepared = None
            self.ground = None
            if self.active:
                self.active.cancel.set()
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            with self.lock:
                # Our own restart needs this acknowledgment before preparation can finish.
                if self.active is None and (not self.backend_preparing or self.map_restarting):
                    response.success = not self.cancellation_unconfirmed
                    response.message = ('Map clearance and cached ground cleared' if response.success
                                        else 'Previous navigation cancellation was not confirmed')
                    return response
            time.sleep(.02)
        response.success = False
        response.message = 'Task did not stop before map switch'
        return response
