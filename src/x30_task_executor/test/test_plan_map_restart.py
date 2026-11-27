#!/usr/bin/env python3
"""Restart handshake over isolated DDS; all robot and map controllers are mocks."""
import copy
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import uuid

from test_backend import BackendRobot
from test_integration import wait_until
os.environ['ROS_DOMAIN_ID'] = '98'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Empty, Header, String
from std_srvs.srv import Trigger
from x30_task_executor.node import TaskExecutor


def main():
    output = Path(tempfile.mkdtemp(prefix='x30_plan_restart_test_'))
    task = json.loads((Path(__file__).parent / 'data/generated_task.json').read_text())['task']
    task['map_id'] = 'target_map'
    task['nodes'][0]['sub_tasks'] = [dict(id='inspect_B', actions=[dict(type=1, duration=.02)])]
    task['leaves'][0].update(q=[.7, -.2, .3, .6])
    request = dict(type='REQUEST', command='device.task.issue.route', msgId='restart-test',
                   data=dict(taskId='task-1', missionId='mission-1', deviceMapId='target_map',
                             start_leaf_id='A', end_leaf_id='C', task_seqs=['inspect_B'],
                             data=copy.deepcopy(task)))
    rclpy.init()
    robot = BackendRobot(task)
    node = TaskExecutor(parameter_overrides=[Parameter('backend_enabled', value=True),
        Parameter('require_map_session', value=True), Parameter('restart_on_task_plan', value=True),
        Parameter('map_restart_timeout', value=1.5), Parameter('ground_timeout', value=.8),
        Parameter('selfcheck_timeout', value=.8), Parameter('task_snapshot_dir', value=str(output)),
        Parameter('task_logging_enabled', value=True), Parameter('task_log_timeout', value=2.),
        Parameter('use_sim_time', value=True)])
    pool = MultiThreadedExecutor(num_threads=8)
    pool.add_node(robot); pool.add_node(node)
    thread = threading.Thread(target=pool.spin, daemon=True)
    thread.start()
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    loc_pub = robot.create_publisher(String, '/dog/localization_status', 10)
    nav_pub = robot.create_publisher(String, '/dog/navigation_status', qos)
    log_events = []
    log_ready = robot.create_publisher(String, '/task_executor/log_ready', 10)

    def log_event(message):
        value = json.loads(message.data)
        log_events.append(value)
        if value.get('kind') == 'begin':
            log_ready.publish(String(data=json.dumps(dict(plan_id=value['plan_id'],
                task_id=value['task_id'], success=True, log_dir=str(output)))))

    log_subscription = robot.create_subscription(String, '/task_executor/log_events', log_event, 1000,
                                                callback_group=robot.group)
    reset = robot.create_client(Trigger, '/task_executor/map_reset')
    state = dict(map_id='old_map', session_id='old_session', state='RUNNING')
    mode, commands, resets, clouds = 'success', [], [], []
    gate = threading.Event()
    gate.set()

    def heartbeat():
        value = dict(state)
        loc_pub.publish(String(data=json.dumps(value)))
        nav_pub.publish(String(data=json.dumps(dict(value, ground_topic=(
            '/navigation_maps/s' + value['session_id'] + '/ground')))))

    def control(message):
        nonlocal state
        commands.append(message)
        if message.header.frame_id == 'stop_loc':
            state = dict(state, state='STOPPING')
            # The real navigation controller also calls map_reset before stopping.
            future = reset.call_async(Trigger.Request())
            wait_until(future.done)
            resets.append(future.result())
            assert future.result().success, future.result().message
            state = dict(state, state='STOPPED')
        else:
            assert message.header.frame_id == 'start_loc'
            state = dict(map_id=message.child_frame_id, session_id=uuid.uuid4().hex, state='STARTING')
            if mode == 'reject':
                state = dict(state, state='ERROR', detail='missing target prior_map.pcd')
                return
            if mode == 'stall':
                return
            gate.wait(timeout=3)
            topic = '/navigation_maps/s' + state['session_id'] + '/ground'
            publisher = robot.create_publisher(PointCloud2, topic, qos)
            clouds.append(publisher)
            publisher.publish(create_cloud_xyz32(Header(frame_id='map'),
                [[i/10, j/10, 0.] for i in range(-5,26) for j in range(-5,6)]))
            transform = TransformStamped()
            transform.header.frame_id = 'map'; transform.child_frame_id = 'base_link'
            transform.transform.translation.z = .5; transform.transform.rotation.w = 1.
            robot.tf.sendTransform(transform)
            state = dict(state, state='RUNNING')

    subscription = robot.create_subscription(Odometry, '/dog/need_odom', control, 10,
                                            callback_group=robot.group)
    timer = robot.create_timer(.03, heartbeat, callback_group=robot.group)
    checks = []
    try:
        wait_until(lambda: node.localization_map is not None and node.navigation_map is not None)
        wait_until(lambda: reset.service_is_ready() and
                   node.localization_command_pub.get_subscription_count() > 0)

        def receive(payload=request, success=True):
            before = len(robot.feedbacks)
            robot.request_pub.publish(String(data=json.dumps(payload)))
            wait_until(lambda: len(robot.feedbacks) > before)
            wait_until(lambda: not node.backend_preparing)
            assert (robot.feedbacks[-1] == 'success') == success, robot.feedbacks[-1]
            return robot.feedbacks[-1]

        receive()
        assert node.task_log_ready['success'] and node.task_log_context['task_id'] == 'task-1'
        checks.append('task_log_collector_acknowledges_before_map_restart')
        assert [m.header.frame_id for m in commands] == ['stop_loc', 'start_loc']
        assert resets[0].success and node.prepared and not robot.goals and not robot.commands
        start = commands[-1]
        assert start.child_frame_id == 'target_map'
        assert [start.pose.pose.position.x, start.pose.pose.position.y, start.pose.pose.position.z] == task['leaves'][0]['pos']
        norm = sum(v*v for v in task['leaves'][0]['q']) ** .5
        q = start.pose.pose.orientation
        assert all(abs(a-b/norm) < 1e-9 for a,b in zip([q.w,q.x,q.y,q.z], task['leaves'][0]['q']))
        checks += ['old_map_stops_before_target_map_starts', 'start_leaf_full_pos_and_quaternion_used',
                   'restart_reset_acknowledges_without_preparation_deadlock',
                   'duplicate_plan_does_not_restart_twice', 'selfcheck_restart_sends_no_robot_goals']
        previous = state['session_id']
        receive()
        assert state['session_id'] != previous and len(commands) == 4
        checks.append('same_map_new_plan_creates_new_localization_session')

        for field, value in [('start_leaf_id', 'missing'), ('deviceMapId', 'wrong_map')]:
            bad = copy.deepcopy(request); bad['data'][field] = value
            count = len(commands)
            receive(bad, False)
            assert len(commands) == count
        bad = copy.deepcopy(request); bad['data']['data']['leaves'][0]['q'] = [0,0,0,0]
        count = len(commands); receive(bad, False)
        assert len(commands) == count
        checks.append('invalid_initial_pose_or_map_metadata_rejected_before_stop')

        robot.generation_mode = 'error'
        receive(success=False)
        assert len(commands) == count
        robot.generation_mode = 'success'
        checks.append('failed_planning_does_not_stop_existing_session')

        mode = 'reject'
        assert 'missing target' in receive(success=False)
        assert node.prepared is None
        checks.append('controller_rejection_prevents_clearance')
        mode = 'success'
        state = dict(map_id='', session_id='', state='STOPPED')
        time.sleep(.1)
        receive()
        checks.append('initially_stopped_controllers_start_from_task_plan')

        gate.clear()
        before = len(robot.feedbacks)
        robot.request_pub.publish(String(data=json.dumps(request)))
        wait_until(lambda: state['state'] == 'STARTING')
        assert node.prepared is None and len(robot.feedbacks) == before
        robot.execute_pub.publish(Empty())
        time.sleep(.1)
        assert node.active is None
        gate.set()
        wait_until(lambda: len(robot.feedbacks) > before)
        assert robot.feedbacks[-1] == 'success'
        checks.append('execute_permission_while_map_loading_is_not_saved')

        mode = 'stall'
        assert 'timed out' in receive(success=False)
        assert node.prepared is None and not node.map_restarting
        checks.append('startup_timeout_rejects_task_and_clears_restart_state')

        mode = 'success'; state = dict(map_id='', session_id='', state='STOPPED')
        time.sleep(.1); receive()
        checks.append('next_request_recovers_after_failed_restart')

        # End-of-task stop uses the same controllers, whose reset callback must
        # observe an idle executor instead of waiting on its finishing worker.
        cancel = robot.create_client(Trigger, '/task_executor/cancel')
        for outcome in ('SUCCEEDED', 'CANCELED', 'FAILED'):
            if node.prepared is None:
                receive()
            before_commands = len(commands)
            plan_id = node.prepared.identity
            before_end = robot.task_statuses.count('task end')
            robot.mode = {'SUCCEEDED': 'success', 'CANCELED': 'hold', 'FAILED': 'abort'}[outcome]
            robot.execute_pub.publish(Empty())
            wait_until(lambda: node.active is not None)
            identity = node.active.identity
            if outcome == 'CANCELED':
                wait_until(lambda: node.active is not None and node.active.goal_handle is not None)
                future = cancel.call_async(Trigger.Request())
                wait_until(future.done)
                assert future.result().success
            wait_until(lambda: any(s.get('execution_id') == identity and s['state'] == outcome
                                   for s in node.status_history))
            wait_until(lambda: node.active is None and state['state'] == 'STOPPED')
            wait_until(lambda: robot.task_statuses.count('task end') == before_end + 1)
            assert len(commands) == before_commands + 1
            assert commands[-1].header.frame_id == 'stop_loc' and commands[-1].child_frame_id == ''
            assert resets[-1].success
            wait_until(lambda: any(e.get('plan_id') == plan_id and e.get('kind') == 'task_status' and
                                   e['data']['state'] == 'task end' for e in log_events))
            ended = [e for e in log_events if e.get('plan_id') == plan_id and e.get('kind') == 'task_status'
                     and e['data']['state'] == 'task end']
            assert len(ended) == 1 and ended[0]['task_id'] == 'task-1'
            checks.append(outcome.lower() + '_sends_one_stop_loc_and_controller_shutdown_completes')
            robot.mode = 'success'
        result = dict(success=True, count=len(checks), checks=checks, output=str(output))
        (output/'summary.json').write_text(json.dumps(result, indent=2))
        (output/'status.json').write_text(json.dumps(node.status_history, indent=2))
        print(json.dumps(result, indent=2), flush=True)
    finally:
        gate.set()
        robot.destroy_timer(timer)
        node.stop(); pool.shutdown(timeout_sec=3); thread.join(timeout=3)
        node.destroy_node(); robot.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
