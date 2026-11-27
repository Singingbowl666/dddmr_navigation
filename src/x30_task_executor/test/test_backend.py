#!/usr/bin/env python3
"""Documented task handshake over DDS in an isolated domain; no robot connected."""
import copy
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import uuid

from test_integration import MockRobot, wait_until
os.environ['ROS_DOMAIN_ID'] = '93'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from x30_task_executor.node import TaskExecutor
from x30_task_executor.backend import parse_request, request_seq_type, unfinished_request


class BackendRobot(MockRobot):
    def __init__(self, task):
        super().__init__()
        self.task = task
        self.generation_mode = 'success'
        self.plan_id_override = None
        self.publish_odom = True
        self.odom_stamp_sec = 0
        self.publish_ptz = True
        self.abort_last = False
        self.feedbacks, self.captures, self.unfinished, self.requests = [], [], [], []
        self.result_pub = self.create_publisher(String, '/dog/task_plan', 10)
        self.request_pub = self.create_publisher(String, '/dog/task_req', 10)
        self.execute_pub = self.create_publisher(Empty, '/dog/task_exec', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.ptz_status_pub = self.create_publisher(String, '/dog/ptz_status', 10)
        self.create_subscription(String, '/dog/task_req', self.generate, 10,
                                 callback_group=self.group)
        self.create_subscription(String, '/dog/task_req_fdb', lambda m: self.feedbacks.append(m.data), 10,
                                 callback_group=self.group)
        self.create_subscription(String, '/dog/continue_exec_query', lambda m: self.captures.append(m.data), 10,
                                 callback_group=self.group)
        self.create_subscription(String, '/dog/unfinished_task_req', lambda m: self.unfinished.append(json.loads(m.data)), 10,
                                 callback_group=self.group)
        self.create_timer(.03, self.sensors, callback_group=self.group)
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.z = .5
        transform.transform.rotation.w = 1.
        self.tf.sendTransform(transform)

    def sensors(self):
        if self.publish_odom:
            odom = Odometry()
            odom.header.frame_id = 'map'
            odom.header.stamp.sec = self.odom_stamp_sec
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.z = .5
            odom.pose.pose.orientation.w = 1.
            self.odom_pub.publish(odom)
        if self.publish_ptz:
            self.ptz_status_pub.publish(String(data=json.dumps(dict(available=True, pan=0., tilt=0., zoom=1.))))

    def generate(self, msg):
        req = json.loads(msg.data)
        self.requests.append(req)
        if self.generation_mode == 'timeout':
            return
        result = dict(plan_id=self.plan_id_override or uuid.uuid4().hex, request=req,
                      success=self.generation_mode == 'success')
        if result['success']:
            result['task'] = self.task
        else:
            result['err_msg'] = 'test generation failure'
        self.result_pub.publish(String(data=json.dumps(result)))
        self.result_pub.publish(String(data=json.dumps(result)))  # duplicate delivery is ignored

    def execute(self, handle):
        saved = self.mode
        if self.abort_last and handle.request.target_pose.pose.position.x > 1.9:
            self.mode = 'abort'
        try:
            return super().execute(handle)
        finally:
            self.mode = saved


def main():
    output = Path(tempfile.mkdtemp(prefix='x30_backend_test_'))
    fixture = json.loads((Path(__file__).parent / 'data/generated_task.json').read_text())['task']
    original = fixture['nodes'][0]['sub_tasks'][0]
    fixture['nodes'][0]['sub_tasks'] = [dict(id='first', name='First', actions=[dict(type=1, duration=.02)]),
                                      dict(original, id='capture', name='Capture')]
    fixture['nodes'][0]['sub_tasks'][1]['actions'][1]['duration'] = .02
    request = dict(type='for task', data=copy.deepcopy(fixture), start_leaf_id='A', end_leaf_id='C',
                   task_seqs=['first', 'capture'], allow_end_at_start=False,
                   traj_default_max_vel=.5, traj_default_max_acc=.5)
    assert parse_request(json.dumps(request)) == request
    remaining = unfinished_request(dict(request, task_seqs=['first', 'capture', 'first']), ['first'])
    assert remaining['task_seqs'] == ['capture', 'first'] and request['task_seqs'] == ['first', 'capture']
    for value in ('[]', '{"type":"for task","data":{},"task_seqs":[2]}', '{"type":"for task","data":{"x":NaN},"task_seqs":[]}'):
        try:
            parse_request(value)
        except ValueError:
            pass
        else:
            raise AssertionError('Invalid JSON accepted')
    rclpy.init()
    robot = BackendRobot(fixture)
    node = TaskExecutor(parameter_overrides=[Parameter('backend_enabled', value=True),
                        Parameter('task_snapshot_dir', value=str(output)), Parameter('auto_start', value=True),
                        Parameter('use_sim_time', value=True), Parameter('selfcheck_timeout', value=.5),
                        Parameter('ground_timeout', value=.5),
                        Parameter('odometry_timeout', value=.2), Parameter('ptz_status_timeout', value=.2),
                        Parameter('navigation_timeout', value=1.5), Parameter('signal_timeout', value=2.),
                        Parameter('ptz_timeout', value=1.), Parameter('cancel_timeout', value=.6)])
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(robot); executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    checks = ['request_validation_and_remaining_subtask_multiplicity']
    try:
        robot.publish_ground()
        wait_until(lambda: node.ground is not None and node.latest_odom and node.latest_ptz_status)
        wait_until(lambda: robot.request_pub.get_subscription_count() > 0 and robot.execute_pub.get_subscription_count() > 0)
        time.sleep(.15)

        def receive(payload=request, passed=True):
            before = len(robot.feedbacks)
            if isinstance(payload, str):
                robot.result_pub.publish(String(data=payload))
            else:
                robot.request_pub.publish(String(data=json.dumps(payload)))
            wait_until(lambda: len(robot.feedbacks) > before)
            assert (robot.feedbacks[-1] == 'success') == passed, robot.feedbacks[-1]
            wait_until(lambda: not node.backend_preparing)

        def terminal(identity, state):
            wait_until(lambda: any(s.get('execution_id') == identity and s['state'] == state for s in node.status_history))
            wait_until(lambda: node.active is None)

        def start():
            robot.execute_pub.publish(Empty())
            wait_until(lambda: node.active is not None)
            return node.active.identity

        def capture(identity):
            wait_until(lambda: node.waiting_signal is not None and node.waiting_signal[0].identity == identity)
            wait_until(lambda: robot.captures and robot.captures[-1] == 'capture')

        robot.execute_pub.publish(Empty()); robot.dog_continue_pub.publish(Empty()); time.sleep(.08)
        assert not robot.goals
        receive()
        time.sleep(.1)
        assert node.prepared is not None and not robot.goals and not robot.commands
        assert Path(node.prepared.task_file).is_file()
        checks += ['selfcheck_only_no_motion_and_clearance_required', 'duplicate_planner_results_are_ignored']
        identity = start(); capture(identity)
        assert node.active is not None  # early continue was ignored
        robot.dog_continue_pub.publish(Empty()); terminal(identity, 'SUCCEEDED')
        wait_until(lambda: robot.task_statuses[-2:] == ['task start', 'task end'])
        assert len(robot.goals) == 4 and robot.captures == ['capture'] and not robot.unfinished
        checks += ['documented_task_request_execute_capture_continue_end_sequence']

        receive(); identity = start(); capture(identity)
        before = len(robot.feedbacks)
        robot.request_pub.publish(String(data=json.dumps(request)))
        wait_until(lambda: len(robot.feedbacks) > before)
        assert robot.feedbacks[-1] == 'Task executor busy' and node.active.identity == identity
        robot.execute_pub.publish(Empty()); time.sleep(.05)
        assert node.active.identity == identity
        canceller = robot.create_client(Trigger, '/task_executor/cancel')
        future = canceller.call_async(Trigger.Request()); wait_until(future.done)
        assert future.result().success
        terminal(identity, 'CANCELED'); wait_until(lambda: robot.unfinished)
        assert robot.unfinished[-1] == dict(request, task_seqs=['capture'])
        checks += ['busy_and_duplicate_execute_do_not_replace_active_task', 'cancel_reports_only_fully_unfinished_subtasks']

        robot.abort_last = True
        receive(); identity = start(); capture(identity)
        robot.dog_continue_pub.publish(Empty()); terminal(identity, 'FAILED')
        assert robot.unfinished[-1] == dict(request, task_seqs=[])
        robot.abort_last = False
        checks.append('navigation_failure_after_inspection_reports_empty_remaining_subtasks')

        receive()
        receive('{bad', passed=False)
        assert node.prepared is None
        robot.execute_pub.publish(Empty()); time.sleep(.08)
        assert node.active is None
        checks.append('invalid_replacement_invalidates_previous_clearance')

        for mode in ('error',):
            robot.generation_mode = mode
            receive(passed=False)
            assert node.prepared is None
            checks.append('generation_' + mode + '_cannot_authorize_execution')
        robot.generation_mode = 'success'
        robot.publish_odom = False
        time.sleep(.25); receive(passed=False)
        assert 'Odometry' in robot.feedbacks[-1]
        checks.append('selfcheck_rejects_stale_localization')
        robot.publish_odom = True
        robot.odom_stamp_sec = 10
        time.sleep(.1); receive(passed=False)
        assert 'transform' in robot.feedbacks[-1]
        checks.append('selfcheck_rejects_transform_stale_relative_to_odometry')
        robot.odom_stamp_sec = 0
        robot.publish_ptz = False
        time.sleep(.25); receive(passed=False)
        assert 'PTZ' in robot.feedbacks[-1]
        checks.append('selfcheck_rejects_stale_camera_feedback_when_camera_required')
        robot.publish_ptz = True

        receive()
        robot.publish_odom = False
        time.sleep(.25)
        before = len(robot.goals)
        identity = start(); terminal(identity, 'FAILED')
        assert len(robot.goals) == before and robot.unfinished[-1]['task_seqs'] == ['first', 'capture']
        checks.append('interfaces_rechecked_after_delayed_clearance_before_motion')
        robot.publish_odom = True

        no_camera = copy.deepcopy(fixture)
        no_camera['nodes'][0]['sub_tasks'] = [dict(id='first', actions=[dict(type=1, duration=.02)])]
        robot.task = no_camera
        robot.publish_ptz = False
        time.sleep(.25)
        receive(dict(request, task_seqs=['first']))
        assert node.prepared is not None
        checks.append('navigation_only_task_does_not_require_ptz')
        robot.plan_id_override = '../opaque-plan-id'
        receive(dict(request, task_seqs=['first']))
        assert Path(node.prepared.task_file).parent == output
        checks.append('opaque_plan_ids_never_control_snapshot_paths')
        robot.plan_id_override = None
        robot.publish_ptz = True
        robot.task = copy.deepcopy(fixture)
        robot.task['task_seq_type'] = 'subtask'
        packet = dict(msgId='backend-subtask-test',type='REQUEST',command='device.task.issue.route',
                      correlationId=None,protocolVersion='1.0',seq=10001,error=None,ext={},
                      data=dict(taskId='task-uuid',missionId='mission-uuid',deviceMapId=fixture['map_id'],
                                start_leaf_id='A',end_leaf_id='C',task_seqs=['first','capture'],
                                allow_end_at_start=False,data=copy.deepcopy(fixture)))
        assert parse_request(json.dumps(packet)) == packet
        assert request_seq_type(packet) == request_seq_type(packet['data']) == 'subtask'
        assert request_seq_type(dict(packet['data'],task_seq_type='node')) == 'subtask'
        partial=copy.deepcopy(packet);partial['data']['task_seqs']=['capture']
        assert unfinished_request(packet,['first'],[]) == partial
        assert unfinished_request(packet,[],['B']) == packet
        empty=copy.deepcopy(packet);empty['data']['task_seqs']=[]
        assert unfinished_request(packet,['first','capture'],['B']) == empty
        assert unfinished_request(packet['data'],['first'],[]) == partial['data']
        receive(packet);identity=start();capture(identity)
        assert node.active.completed_subtasks == ['first'] and node.active.completed_nodes == []
        future=canceller.call_async(Trigger.Request());wait_until(future.done)
        terminal(identity,'CANCELED')
        assert robot.unfinished[-1] == partial
        assert packet['data']['task_seqs'] == ['first','capture']
        checks.append('partial_node_reports_only_unfinished_subtask_and_preserves_backend_metadata')

        receive(packet);identity=start();capture(identity)
        robot.dog_continue_pub.publish(Empty());terminal(identity,'SUCCEEDED')
        assert any(s.get('execution_id')==identity and s['state']=='NODE_COMPLETED' and s['label']=='B' for s in node.status_history)
        checks.append('backend_selected_subtasks_complete_before_parent_node')

        robot.abort_last=True
        receive(packet);identity=start();capture(identity)
        robot.dog_continue_pub.publish(Empty());terminal(identity,'FAILED')
        assert robot.unfinished[-1] == empty
        checks.append('backend_return_failure_keeps_completed_inspection_points_out_of_remaining')
        robot.abort_last=False

        # Legacy explicit node selection still completes atomically at node level.
        robot.task['task_seq_type']='node'
        legacy_node=dict(request,task_seq_type='node',task_seqs=['B'])
        assert request_seq_type(legacy_node)=='node'
        receive(legacy_node);identity=start();capture(identity)
        future=canceller.call_async(Trigger.Request());wait_until(future.done)
        terminal(identity,'CANCELED')
        assert robot.unfinished[-1] == legacy_node
        checks.append('legacy_node_mode_keeps_partially_completed_node')

        robot.abort_last=True
        robot.task['nodes'][0]['sub_tasks']=[]
        receive(legacy_node);identity=start();terminal(identity,'FAILED')
        assert robot.unfinished[-1] == dict(legacy_node,task_seqs=[])
        checks.append('navigation_only_node_completes_on_arrival_and_end_failure_keeps_empty_remaining')
        robot.abort_last=False
        summary = dict(success=True, checks=checks, count=len(checks), output=str(output))
        (output/'summary.json').write_text(json.dumps(summary, indent=2))
        (output/'status.json').write_text(json.dumps(node.status_history, indent=2))
        (output/'unfinished.json').write_text(json.dumps(robot.unfinished, indent=2))
        print(json.dumps(summary, indent=2), flush=True)
    finally:
        node.stop(); executor.shutdown(timeout_sec=3); thread.join(timeout=3)
        node.destroy_node(); robot.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
