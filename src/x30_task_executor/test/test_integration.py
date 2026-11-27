#!/usr/bin/env python3
"""Real DDS/actions/services in an isolated domain; no robot interfaces used."""
import copy
import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time

os.environ['ROS_DOMAIN_ID'] = '91'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from dddmr_sys_core.action import PToPMoveBase
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Empty, Header, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster

from x30_task_executor.node import TaskExecutor


def wait_until(predicate, timeout=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.02)
    raise AssertionError('Timed out waiting for test condition')


class MockRobot(Node):
    def __init__(self):
        super().__init__('executor_mock_robot')
        self.group = ReentrantCallbackGroup()
        self.goals, self.commands, self.timeline = [], [], []
        self.quaternions = []
        self.mode, self.ptz_mode, self.cancel_count = 'success', 'success', 0
        self.reject_cancel = False
        self.server = ActionServer(self, PToPMoveBase, '/p2p_move_base', self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=self.group)
        self.ptz_pub = self.create_publisher(String, '/dog/ptz_result', 20)
        self.create_subscription(String, '/dog/ptz_cmd', self.command, 20, callback_group=self.group)
        self.continue_pub = self.create_publisher(String, '/task_executor/continue', 10)
        self.dog_continue_pub = self.create_publisher(Empty, '/dog/continue_exec', 10)
        self.task_statuses = []
        self.localization_commands = []
        self.create_subscription(Odometry, '/dog/need_odom',
                                 self.localization_commands.append, 10, callback_group=self.group)
        self.create_subscription(String, '/dog/task_status',
                                 lambda msg: self.task_statuses.append(msg.data), 10,
                                 callback_group=self.group)
        self.ground_pub = self.create_publisher(PointCloud2, '/mapground',
                                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf = StaticTransformBroadcaster(self)

    def publish_ground(self, frame='map'):
        cloud = create_cloud_xyz32(Header(frame_id=frame),
                                   [[i / 10, j / 10, 0.] for i in range(-5, 26) for j in range(-5, 6)])
        self.ground_pub.publish(cloud)

    def accept(self, request):
        if self.mode == 'late_accept':
            time.sleep(.35)
        return GoalResponse.REJECT if self.mode == 'reject' else GoalResponse.ACCEPT

    def cancel(self, handle):
        self.cancel_count += 1
        return CancelResponse.REJECT if self.reject_cancel else CancelResponse.ACCEPT

    def execute(self, handle):
        pose = handle.request.target_pose
        p, q = pose.pose.position, pose.pose.orientation
        self.goals.append([p.x, p.y, p.z, 2 * math.atan2(q.z, q.w)])
        self.quaternions.append([q.w, q.x, q.y, q.z])
        self.timeline.append(('nav', list(self.goals[-1])))
        mode = self.mode
        deadline = time.monotonic() + (5. if mode in ('hold', 'late_accept') else .06)
        while time.monotonic() < deadline:
            if handle.is_cancel_requested:
                handle.canceled()
                return PToPMoveBase.Result()
            feedback = PToPMoveBase.Feedback()
            feedback.base_position.header.frame_id = 'map'
            feedback.base_position.transform.translation.x = p.x - .2
            feedback.base_position.transform.translation.y = p.y
            feedback.base_position.transform.rotation = q
            feedback.current_decision = 'd_controlling'
            handle.publish_feedback(feedback)
            time.sleep(.01)
        result = PToPMoveBase.Result()
        if mode == 'abort':
            result.status = 2
            handle.abort()
        else:
            transform = TransformStamped()
            transform.header.frame_id = 'map'
            transform.child_frame_id = 'base_link'
            transform.transform.translation.x = p.x
            transform.transform.translation.y = p.y
            transform.transform.translation.z = p.z + .5
            transform.transform.rotation = q
            self.tf.sendTransform(transform)
            handle.succeed()  # result.status intentionally remains DDDMR's default 0
        return result

    def command(self, msg):
        value = json.loads(msg.data)
        self.commands.append(value)
        self.timeline.append(('ptz', value))
        if value['type'] != 'GOTO':
            return
        target = {key: value['data'][key] for key in ('pan', 'tilt', 'zoom')}
        # An unrelated camera result must not release the executor's wait.
        wrong = dict(target, pan=(target['pan'] + 20) % 360)
        self.ptz_pub.publish(String(data=json.dumps(dict(state='OK', target=wrong, reached=wrong))))

        if self.ptz_mode == 'manual':
            return  # The test explicitly acknowledges only the initial camera move.

        def reply():
            time.sleep(.08)
            state = 'ERROR' if self.ptz_mode == 'error' else 'OK'
            self.ptz_pub.publish(String(data=json.dumps(dict(state=state, target=target, reached=target))))
        threading.Thread(target=reply, daemon=True).start()


def main():
    output = Path(tempfile.mkdtemp(prefix='x30_task_executor_test_'))
    fixture = json.loads((Path(__file__).parent / 'data/generated_task.json').read_text())
    # Exercise the same wait action without slowing every case by two seconds.
    fixture['task']['nodes'][0]['sub_tasks'][0]['actions'][1]['duration'] = .05
    task_file = output / 'task.json'
    task_file.write_text(json.dumps(fixture))
    rclpy.init()
    robot = MockRobot()
    node = TaskExecutor(parameter_overrides=[Parameter('auto_start', value=False),
                        Parameter('task_file', value=str(task_file)), Parameter('use_sim_time', value=True),
                        Parameter('navigation_timeout', value=1.2), Parameter('ground_timeout', value=.6),
                        Parameter('ptz_timeout', value=1.5), Parameter('signal_timeout', value=.6),
                        Parameter('cancel_timeout', value=.6)])
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(robot)
    executor.add_node(node)
    spinning = threading.Thread(target=executor.spin, daemon=True)
    spinning.start()
    checks = []
    try:
        robot.publish_ground()
        wait_until(lambda: node.ground is not None)
        starter = robot.create_client(Trigger, '/task_executor/start')
        canceller = robot.create_client(Trigger, '/task_executor/cancel')
        assert starter.wait_for_service(timeout_sec=3)

        def service(client):
            future = client.call_async(Trigger.Request())
            wait_until(future.done)
            return future.result()

        ends_before = {}

        def run_case(payload=None, dry=False):
            wait_until(lambda: node.active is None)
            if payload is not None:
                task_file.write_text(json.dumps(payload))
            results = node.set_parameters([Parameter('dry_run', value=dry)])
            assert all(r.successful for r in results)
            count = robot.task_statuses.count('task end')
            response = service(starter)
            assert response.success, response.message
            ends_before[response.message] = count
            return response.message

        def finished(identity, state):
            wait_until(lambda: any(s.get('execution_id') == identity and s['state'] == state
                                   for s in node.status_history))
            wait_until(lambda: node.active is None)
            ctx_started = any(s.get('execution_id') == identity and s['state'] == 'RUNNING'
                              for s in node.status_history)
            expected = ends_before[identity] + int(ctx_started)
            wait_until(lambda: robot.task_statuses.count('task end') == expected and
                       len(robot.localization_commands) == expected)
            assert all(m.header.frame_id == 'stop_loc' and m.child_frame_id == ''
                       for m in robot.localization_commands)

        def waiting(identity):
            wait_until(lambda: any(s.get('execution_id') == identity and s['state'] == 'WAITING_FOR_SIGNAL'
                                   for s in node.status_history))
            return next(s for s in reversed(node.status_history)
                        if s.get('execution_id') == identity and s['state'] == 'WAITING_FOR_SIGNAL')

        identity = run_case(fixture)
        signal_state = waiting(identity)
        before = len(robot.goals)
        assert before == 3, robot.goals
        assert not service(starter).success
        robot.continue_pub.publish(String(data=json.dumps(dict(wait_id='wrong-token'))))
        time.sleep(.12)
        assert len(robot.goals) == before
        robot.continue_pub.publish(String(data=json.dumps(dict(wait_id=signal_state['wait_id'], execution_id=identity))))
        finished(identity, 'SUCCEEDED')
        assert len(robot.goals) == 4, robot.goals
        assert all(g[2] == 0 for g in robot.goals)
        from x30_task_executor.core import normalized_quaternion, quaternion_yaw
        expected_q = normalized_quaternion(fixture['task']['nodes'][0]['q'])
        assert all(abs(a-b) < 1e-6 for a,b in zip(robot.quaternions[2], expected_q))
        assert abs(quaternion_yaw(robot.quaternions[2]) - math.pi / 2) < 1e-6
        assert abs(robot.quaternions[2][1]) > .01 and abs(robot.quaternions[2][2]) > .01
        assert robot.commands[0]['data']['pan'] == 350
        assert robot.commands[0]['data']['tilt'] == -20
        assert robot.commands[0]['data']['zoom'] == 2.5
        assert robot.commands[1]['data']['pan'] == 0
        assert robot.commands[1]['data']['tilt'] == 0
        assert node.get_clock().now().nanoseconds == 0
        statuses = [s for s in node.status_history if s.get('execution_id') == identity]
        reached = [s for s in statuses if s['state'] == 'NAV_REACHED']
        progress = [s for s in statuses if s['state'] == 'NAV_PROGRESS']
        assert len(reached) == 4 and all(s['action_status'] == 4 for s in reached)
        assert all(abs(s['xy_error'] - .2) < 1e-6 for s in reached)
        assert progress and all(s['navigation_state'] == 'd_controlling' for s in progress)
        checks += ['file_task_sequence_ground_projection_and_node_heading',
                   'ptz_calibration_and_correlated_arrival_results',
                   'wait_signal_token_and_busy_rejection', 'execution_with_frozen_ros_clock',
                   'navigation_feedback_and_confirmed_arrival_status']

        # Initial positioning must await arrival; the final 0/0 reset must not.
        robot.ptz_mode = 'manual'
        command_count = len(robot.commands)
        identity = run_case(fixture)
        wait_until(lambda: any(s.get('execution_id') == identity and s['state'] == 'WAITING_FOR_PTZ'
                               for s in node.status_history))
        time.sleep(.12)
        assert len(robot.commands) == command_count + 1
        assert not any(s.get('execution_id') == identity and s['state'] == 'WAITING_FOR_SIGNAL'
                       for s in node.status_history)
        first = robot.commands[-1]['data']
        target = {key: first[key] for key in ('pan', 'tilt', 'zoom')}
        robot.ptz_pub.publish(String(data=json.dumps(dict(state='OK', target=target, reached=target))))
        waiting(identity)
        robot.dog_continue_pub.publish(Empty())
        finished(identity, 'SUCCEEDED')  # No matching reset result was ever published.
        reset = robot.commands[-1]
        assert len(robot.commands) == command_count + 2
        assert reset['type'] == 'GOTO' and reset['data']['pan'] == 0 and reset['data']['tilt'] == 0
        waits = [s for s in node.status_history
                 if s.get('execution_id') == identity and s['state'] == 'WAITING_FOR_PTZ']
        assert len(waits) == 1
        checks.append('3123_initial_camera_waits_and_zero_reset_continues_without_arrival_result')
        robot.ptz_mode = 'success'

        wait_until(lambda: robot.dog_continue_pub.get_subscription_count() > 0)
        robot.dog_continue_pub.publish(Empty())
        time.sleep(.08)
        identity = run_case(fixture)
        waiting(identity)
        time.sleep(.08)
        assert node.active is not None  # an earlier Empty must not release this wait
        robot.dog_continue_pub.publish(Empty())
        finished(identity, 'SUCCEEDED')
        wait_until(lambda: robot.task_statuses[-2:] == ['task start', 'task end'])
        completed = [s for s in node.status_history
                     if s.get('execution_id') == identity and s['state'] == 'SUBTASK_COMPLETED']
        assert [s['label'] for s in completed] == [fixture['task']['nodes'][0]['sub_tasks'][0]['id']]
        checks += ['documented_empty_continue_ignores_early_messages',
                   'documented_task_start_end_and_subtask_completion']

        nav_count, camera_count = len(robot.goals), len(robot.commands)
        stop_count = len(robot.localization_commands)
        identity = run_case(fixture, dry=True)
        finished(identity, 'SUCCEEDED')
        assert len(robot.goals) == nav_count and len(robot.commands) == camera_count
        assert len(robot.localization_commands) == stop_count
        checks.append('preview_never_sends_navigation_or_camera_commands')

        invalid = copy.deepcopy(fixture)
        invalid['task']['leaves'][-1]['pos'] = [50., 0., .5]
        identity = run_case(invalid)
        finished(identity, 'FAILED')
        assert len(robot.goals) == nav_count
        checks.append('preflight_rejects_unprojectable_final_goal_before_any_motion')

        invalid = copy.deepcopy(fixture)
        invalid['task']['nodes'][0]['sub_tasks'][0]['actions'][-1]['type'] = 99
        identity = run_case(invalid)
        finished(identity, 'FAILED')
        assert len(robot.goals) == nav_count
        checks.append('preflight_rejects_late_unsupported_actions')

        for mode in ('reject', 'abort', 'hold'):
            robot.mode = mode
            before_commands = len(robot.commands)
            before_cancels = robot.cancel_count
            identity = run_case(fixture)
            finished(identity, 'FAILED')
            assert not any(s.get('execution_id') == identity and s['state'] == 'NAV_REACHED'
                           for s in node.status_history)
            assert len(robot.commands) == before_commands
            if mode == 'hold':
                assert robot.cancel_count > before_cancels
            checks.append('navigation_' + mode + '_stops_remaining_task')
        robot.mode = 'success'

        robot.ptz_mode = 'error'
        before = len(robot.goals)
        identity = run_case(fixture)
        finished(identity, 'FAILED')
        assert len(robot.goals) == before + 3
        assert robot.commands[-1]['type'] == 'STOP'
        checks.append('ptz_failure_stops_task_and_owned_camera_command')
        robot.ptz_mode = 'success'

        identity = run_case(fixture)
        waiting(identity)
        before = len(robot.goals)
        assert service(canceller).success
        finished(identity, 'CANCELED')
        time.sleep(.1)
        assert len(robot.goals) == before
        checks.append('cancel_while_waiting_for_backend_signal')

        robot.mode = 'hold'
        before = len(robot.goals)
        before_cancels = robot.cancel_count
        identity = run_case(fixture)
        wait_until(lambda: len(robot.goals) > before)
        assert service(canceller).success
        finished(identity, 'CANCELED')
        assert robot.cancel_count > before_cancels
        checks.append('cancel_active_navigation_goal')

        robot.mode = 'late_accept'
        before_cancels = robot.cancel_count
        identity = run_case(fixture)
        wait_until(lambda: any(s.get('execution_id') == identity and s['state'] == 'NAVIGATING'
                               for s in node.status_history))
        assert service(canceller).success
        finished(identity, 'CANCELED')
        wait_until(lambda: robot.cancel_count > before_cancels)
        checks.append('cancel_late_accepted_goal')
        robot.mode = 'success'

        robot.publish_ground('wrong_frame')
        wait_until(lambda: node.ground is None)
        before = len(robot.goals)
        identity = run_case(fixture)
        finished(identity, 'FAILED')
        assert len(robot.goals) == before
        checks.append('wrong_frame_ground_cannot_reuse_old_cloud')

        robot.publish_ground()
        wait_until(lambda: node.ground is not None)
        robot.mode, robot.reject_cancel = 'hold', True
        before = len(robot.goals)
        identity = run_case(fixture)
        wait_until(lambda: len(robot.goals) > before)
        ctx = node.active
        assert service(canceller).success
        finished(identity, 'CANCEL_UNCONFIRMED')
        assert not service(starter).success
        robot.reject_cancel = False
        cleanup = ctx.goal_handle.cancel_goal_async()
        wait_until(cleanup.done)
        checks.append('unconfirmed_cancel_blocks_new_execution')
        result = dict(success=True, count=len(checks), checks=checks, output=str(output))
        (output / 'summary.json').write_text(json.dumps(result, indent=2))
        (output / 'goal_history.json').write_text(json.dumps(robot.goals, indent=2))
        (output / 'status_history.json').write_text(json.dumps(node.status_history, indent=2))
        print(json.dumps(result, indent=2), flush=True)
    finally:
        node.stop()
        executor.shutdown(timeout_sec=3)
        spinning.join(timeout=3)
        node.destroy_node()
        robot.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
