#!/usr/bin/env python3
"""DDS checks for map IDs, stale ground publishers and task cancellation."""
import copy
import json
import os
from pathlib import Path
import tempfile
import threading
import time

from test_backend import BackendRobot
from test_integration import wait_until
os.environ['ROS_DOMAIN_ID'] = '95'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Empty, Header, String
from std_srvs.srv import Trigger
from x30_task_executor.node import TaskExecutor


def main():
    output = Path(tempfile.mkdtemp(prefix='x30_map_session_test_'))
    task = json.loads((Path(__file__).parent / 'data/generated_task.json').read_text())['task']
    task['map_id'] = 'map_A'
    task['nodes'][0]['sub_tasks'] = [dict(id='inspect_B', name='Inspection', actions=[dict(type=1, duration=.02)])]
    request = dict(type='for task', deviceMapId='map_A', data=task, start_leaf_id='A', end_leaf_id='C',
                   task_seqs=['inspect_B'], allow_end_at_start=False,
                   traj_default_max_vel=.5, traj_default_max_acc=.5)
    rclpy.init()
    robot = BackendRobot(task)
    node = TaskExecutor(parameter_overrides=[Parameter('backend_enabled', value=True),
        Parameter('require_map_session', value=True), Parameter('auto_start', value=False),
        Parameter('task_snapshot_dir', value=str(output)), Parameter('selfcheck_timeout', value=.7),
        Parameter('ground_timeout', value=.7), Parameter('navigation_timeout', value=2.),
        Parameter('cancel_timeout', value=1.)])
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(robot); executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    loc_pub = robot.create_publisher(String, '/dog/localization_status', 10)
    nav_pub = robot.create_publisher(String, '/dog/navigation_status', qos)
    state = dict(map_id='map_A', session_id='session_A', state='RUNNING')
    ground_topic = '/navigation_maps/ssession_A/ground'
    nav_override = None
    def heartbeat():
        loc_pub.publish(String(data=json.dumps(state)))
        nav_pub.publish(String(data=json.dumps(dict(state if nav_override is None else nav_override,
                                                   ground_topic=ground_topic))))
    timer = robot.create_timer(.05, heartbeat, callback_group=robot.group)
    checks = []
    try:
        def session_ground(topic, height):
            publisher = robot.create_publisher(PointCloud2, topic, qos)
            cloud = create_cloud_xyz32(Header(frame_id='map'), [[i/10,j/10,height]
                                      for i in range(-5,26) for j in range(-5,6)])
            publisher.publish(cloud)
            return publisher, cloud
        old_pub, old_cloud = session_ground(ground_topic, 0.)
        robot.publish_ground()
        wait_until(lambda: node.ground is not None and node.latest_odom)
        checks.append('ground_bound_to_selected_session_publisher')

        def receive(payload, expected=True):
            robot.task = payload['data']
            before = len(robot.feedbacks)
            robot.request_pub.publish(String(data=json.dumps(payload)))
            wait_until(lambda: len(robot.feedbacks) > before)
            assert (robot.feedbacks[-1] == 'success') == expected, robot.feedbacks[-1]
            return robot.feedbacks[-1]

        bad = copy.deepcopy(request); bad['deviceMapId'] = 'wrong_map'
        assert 'deviceMapId' in receive(bad, False)
        assert not robot.goals
        checks.append('backend_deviceMapId_mismatch_rejected_before_motion')

        bad = copy.deepcopy(request); bad['data']['map_id'] = 'wrong_map'; bad['deviceMapId'] = 'wrong_map'
        assert 'active map' in receive(bad, False)
        checks.append('task_graph_map_mismatch_rejected_before_motion')

        receive(request)
        assert node.prepared is not None
        state = dict(state, session_id='new_session_same_map')
        ground_topic = '/navigation_maps/snew_session_same_map/ground'
        old_pub, old_cloud = session_ground(ground_topic, 0.)
        wait_until(lambda: node.prepared is None)
        robot.execute_pub.publish(Empty())
        time.sleep(.1)
        assert node.active is None and not robot.goals
        checks.append('new_localization_session_invalidates_previous_execution_clearance')

        # A disagreement between navigation and localization cannot self-check.
        nav_override = dict(state, map_id='map_B')
        wait_until(lambda: node.ground is None)
        assert 'map' in receive(request, False).lower()
        checks.append('navigation_localization_mismatch_rejected')
        nav_override = None
        wait_until(lambda: node.ground is not None)

        receive(request)
        robot.mode = 'hold'
        robot.execute_pub.publish(Empty())
        wait_until(lambda: node.active is not None and node.active.goal_handle is not None)
        state = dict(state, state='STOPPING')
        reset = robot.create_client(Trigger, '/task_executor/map_reset')
        assert reset.wait_for_service(timeout_sec=2)
        future = reset.call_async(Trigger.Request())
        wait_until(future.done)
        assert future.result().success, future.result().message
        assert node.active is None and node.prepared is None and node.ground is None
        assert robot.cancel_count >= 1 and not node.cancellation_unconfirmed
        checks.append('map_switch_cancels_owned_navigation_before_acknowledgment')
        robot.mode = 'success'

        # Keep an old transient-local ground publisher alive to emulate a stale bridge.
        old_topic = ground_topic
        ground_topic = '/navigation_maps/ssession_B/ground'
        new_pub, cloud = session_ground(ground_topic, .2)
        state = dict(map_id='map_B', session_id='session_B', state='RUNNING')
        wait_until(lambda: ground_topic in node.ground_candidates and
                   node.ground is node.ground_candidates[ground_topic])
        old_pub.publish(old_cloud)
        robot.publish_ground()
        time.sleep(.15)
        assert node.ground is node.ground_candidates[ground_topic]
        assert abs(node.ground.project([1.,0.,.7])[2]-.2) < 1e-6
        checks.append('late_old_ground_cloud_cannot_replace_selected_map_ground')

        second = copy.deepcopy(request); second['data']['map_id']='map_B'; second['deviceMapId']='map_B'
        for endpoint in second['data']['leaves'] + second['data']['nodes']:
            endpoint['pos'][2] += .2
        for edge in second['data']['edges']:
            for point in edge.get('wps', []):
                point[2] += .2
        receive(second)
        robot.execute_pub.publish(Empty())
        wait_until(lambda: any(s['state']=='SUCCEEDED' for s in node.status_history))
        wait_until(lambda: node.active is None)
        assert all(abs(goal[2]-.2)<1e-6 for goal in robot.goals[-4:])
        checks.append('matching_new_map_executes_using_its_ground_height')

        result=dict(success=True,count=len(checks),checks=checks,output=str(output))
        (output/'summary.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(result,indent=2),flush=True)
    finally:
        robot.destroy_timer(timer)
        node.stop();executor.shutdown(timeout_sec=3);thread.join(timeout=3)
        node.destroy_node();robot.destroy_node();rclpy.shutdown()


if __name__ == '__main__':
    main()
