import copy
import json
import math
from pathlib import Path
import tempfile
import unittest

from x30_task_executor.core import GroundMap, camera_target, compile_task, load_task
from scipy.spatial.transform import Rotation


FIXTURE = Path(__file__).parent / 'data/generated_task.json'


def task_fixture():
    return load_task(FIXTURE)


def ground_fixture():
    return GroundMap([[i / 10, j / 10, 0.] for i in range(-5, 26) for j in range(-5, 6)])


class CoreTests(unittest.TestCase):
    def test_node_completes_after_all_subtasks_and_navigation_only_node_after_arrival(self):
        task=task_fixture()
        task['task_seq_type']='node'
        task['nodes'][0]['sub_tasks'].append(dict(id='second',actions=[dict(type=1,duration=.1)]))
        steps=compile_task(task,ground_fixture())
        completed=[s for s in steps if s.data.get('node_final')]
        self.assertEqual(len(completed),1)
        self.assertEqual(completed[0].data['sub_task_id'],'second')
        task['nodes'][0]['sub_tasks']=[]
        completed=[s for s in compile_task(task,ground_fixture()) if s.data.get('node_final')]
        self.assertEqual([(s.kind,s.data['node_id']) for s in completed],[('navigate','B')])

    def test_full_quaternion_overrides_yaw_and_preserves_roll_pitch_for_nodes_and_leaves(self):
        task = task_fixture()
        xyzw = Rotation.from_euler('xyz', [.3, -.2, 1.1]).as_quat()
        expected = [xyzw[3], *xyzw[:3]]
        node = task['nodes'][0]
        node.update(q=[2*v for v in expected], yaw=-2.)
        task['leaves'][-1].update(q=[-v for v in expected], yaw=-2.)
        nav = [s for s in compile_task(task, ground_fixture()) if s.kind == 'navigate']
        for actual, desired in zip(nav[2].data['q'], expected):
            self.assertAlmostEqual(actual, desired)
        for actual, desired in zip(nav[-1].data['q'], [-v for v in expected]):
            self.assertAlmostEqual(actual, desired)
        self.assertAlmostEqual(nav[2].data['yaw'], 1.1)
        self.assertAlmostEqual(nav[-1].data['yaw'], 1.1)

    def test_q_only_nodes_and_legacy_yaw_files_both_work(self):
        task = task_fixture()
        node = task['nodes'][0]
        node.pop('yaw', None)
        node['q'] = [1., 0., 0., -1.]
        nav = [s for s in compile_task(task, ground_fixture()) if s.kind == 'navigate']
        self.assertAlmostEqual(nav[2].data['yaw'], -math.pi/2)
        del node['q']
        node['yaw'] = .7
        nav = [s for s in compile_task(task, ground_fixture()) if s.kind == 'navigate']
        self.assertAlmostEqual(nav[2].data['yaw'], .7)
        self.assertAlmostEqual(nav[2].data['q'][3], math.sin(.35))

    def test_invalid_q_never_falls_back_to_yaw(self):
        for invalid in (None, [], [1., 0., 0.], [0., 0., 0., 0.], [True, 0., 0., 0.],
                        ['1', 0., 0., 0.], [float('nan'), 0., 0., 0.], [float('inf'), 0., 0., 0.]):
            for key in ('nodes', 'leaves'):
                task = task_fixture()
                task[key][0].update(q=invalid, yaw=.5)
                with self.subTest(key=key, q=invalid), self.assertRaises(ValueError):
                    compile_task(task, ground_fixture())

    def test_original_task_gen_file_sequence_and_ground_yaw(self):
        steps = compile_task(task_fixture(), ground_fixture())
        nav = [s for s in steps if s.kind == 'navigate']
        self.assertEqual([s.label for s in nav], ['A', 'edge_0|+/wp_1', 'B', 'C'])
        self.assertTrue(all(s.data['position'][2] == 0 for s in nav))
        self.assertAlmostEqual(nav[2].data['yaw'], math.pi / 2)
        self.assertEqual(nav[-1].data['source_position'], [2., 0., 0.])
        self.assertEqual([s.data['action']['type'] for s in steps if s.kind == 'action'], [3, 1, 2, 3])

    def test_leaf_takeoff_offset_is_not_added_to_ground_goal(self):
        task = task_fixture()
        task['edges'][-1]['wps'][-1][2] = 500
        task['leaves'][-1]['take_off_height'] = 500
        nav = [s for s in compile_task(task, ground_fixture()) if s.kind == 'navigate']
        self.assertEqual(nav[-1].data['position'], [2., 0., 0.])

    def test_subtask_metadata_keeps_point_context_and_last_action_boundary(self):
        task = task_fixture()
        steps = compile_task(task, ground_fixture())
        actions = [s for s in steps if s.kind == 'action']
        sub = task['nodes'][0]['sub_tasks'][0]
        self.assertTrue(all(s.data['sub_task_id'] == sub['id'] for s in actions))
        self.assertTrue(all(s.data['node_id'] == 'B' for s in actions))
        self.assertEqual([s.data['sub_task_final'] for s in actions], [False, False, False, True])
        task['nodes'][0]['pos'][0] = 99.
        self.assertEqual(actions[0].data['point']['pos'][0], 1.)

    def test_multi_level_ground_uses_recorded_height(self):
        ground = GroundMap([[1., 1., 0.], [1., 1., 3.]])
        self.assertEqual(ground.project([1., 1., 3.5]), [1., 1., 3.])
        self.assertEqual(ground.project([1., 1., .5]), [1., 1., 0.])

    def test_ground_holes_do_not_fall_back_to_remote_points(self):
        with self.assertRaises(ValueError):
            GroundMap([[0., 0., 0.]]).project([10., 0., .5])

    def test_wrong_height_and_empty_cloud_rejected(self):
        with self.assertRaises(ValueError):
            GroundMap([[0., 0., 3.]]).project([0., 0., .5])
        with self.assertRaises(ValueError):
            GroundMap([[float('nan'), 0., 0.]])

    def test_relative_ptz_keeps_task_angle_signs(self):
        action = task_fixture()['nodes'][0]['sub_tasks'][0]['actions'][0]
        target = camera_target(action, 2.3)
        self.assertEqual(target, dict(pan=350., tilt=-20., zoom=2.5))
        for yaw in (-30., 30.):
            for pitch in (-20., 20.):
                sample = dict(action, cam_yaw_deg=yaw, cam_pitch_deg=pitch)
                self.assertEqual(camera_target(sample, 2.3),
                                 dict(pan=yaw % 360, tilt=pitch, zoom=2.5))
        calibrated = camera_target(action, -1., pan_zero=20., pan_sign=-1., tilt_sign=-1.)
        self.assertEqual(calibrated, dict(pan=30., tilt=20., zoom=2.5))

    def test_world_ptz_uses_current_robot_heading_and_explicit_reset(self):
        action = copy.deepcopy(task_fixture()['nodes'][0]['sub_tasks'][0]['actions'][0])
        action.update(cam_yaw_ref=1, cam_yaw_deg=80.)
        self.assertEqual(camera_target(action, math.pi / 2)['pan'], 350.)
        reset = task_fixture()['nodes'][0]['sub_tasks'][0]['actions'][-1]
        self.assertEqual((reset['cam_yaw_deg'], reset['cam_pitch_deg'], reset['need_wait']), (361, 91, False))
        self.assertEqual(camera_target(reset, 1.), dict(pan=0., tilt=0., zoom=1.))

    def test_camera_reset_requires_paired_361_91_and_181_is_an_actual_angle(self):
        reset = task_fixture()['nodes'][0]['sub_tasks'][0]['actions'][-1]
        for ref in (0, 1):
            target = camera_target(dict(reset, cam_yaw_ref=ref), 2.3,
                                   pan_zero=17., pan_sign=-1., tilt_sign=-1.)
            self.assertEqual(target, dict(pan=0., tilt=0., zoom=1.))
        action = dict(reset, cam_yaw_deg=0., cam_pitch_deg=0.)
        for yaw in (-180., 0., 91., 180., 181., 302.05, 360.):
            self.assertEqual(camera_target(dict(action, cam_yaw_deg=yaw), 1.)['pan'], yaw % 360)
        world = dict(action, cam_yaw_ref=1, cam_yaw_deg=181)
        self.assertEqual(camera_target(world, math.pi/2)['pan'], 91.)
        for yaw in (-181., 361.):
            with self.assertRaisesRegex(ValueError, 'yaw'):
                camera_target(dict(action, cam_yaw_deg=yaw), 0.)
        for pitch in (-91., 90.1, 91.):
            with self.assertRaisesRegex(ValueError, 'pitch'):
                camera_target(dict(action, cam_pitch_deg=pitch), 0.)
            task = task_fixture()
            task['nodes'][0]['sub_tasks'][0]['actions'][-1]['cam_yaw_deg'] = 0.
            task['nodes'][0]['sub_tasks'][0]['actions'][-1]['cam_pitch_deg'] = pitch
            with self.assertRaisesRegex(ValueError, 'pitch'):
                compile_task(task, ground_fixture())

    def test_raw_task_file_and_failed_generation_envelope(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'task.json'
            raw = task_fixture()
            path.write_text(json.dumps(raw))
            self.assertEqual(load_task(path), raw)
            path.write_text(json.dumps(dict(success=False, err_msg='no route')))
            with self.assertRaisesRegex(ValueError, 'no route'):
                load_task(path)

    def test_bad_late_action_and_unreachable_last_goal_rejected(self):
        task = task_fixture()
        task['nodes'][0]['sub_tasks'][0]['actions'][-1] = dict(type=99)
        with self.assertRaises(ValueError):
            compile_task(task, ground_fixture())
        task = task_fixture()
        task['leaves'][-1]['pos'] = [50., 0., .5]
        with self.assertRaises(ValueError):
            compile_task(task, ground_fixture())

    def test_unimplemented_motion_constraints_fail_explicitly(self):
        for key, value in [('type', 1), ('dir_mask', 3), ('max_vel', .2), ('rot_dir', 1)]:
            task = task_fixture()
            task['edges'][0][key] = value
            with self.assertRaises(ValueError, msg=key):
                compile_task(task, ground_fixture())

    def test_merged_edge_id_is_an_opaque_reference(self):
        task = task_fixture()
        old_id = task['edges'][0]['id']
        task['edges'][0]['id'] = 'part_1|+,part_2|+'
        for seq in task['seqs']:
            if seq['id'] == old_id:
                seq['id'] = task['edges'][0]['id']
        self.assertTrue(any('part_1|+,part_2|+' in s.label for s in compile_task(task, ground_fixture())))

    def test_reverse_path_preserves_waypoint_order(self):
        task = task_fixture()
        edge = task['edges'][0]
        edge['dir_mask'] = 2
        edge['n1'], edge['n2'] = edge['n2'], edge['n1']
        edge['wps'].reverse()
        nav = [s for s in compile_task(task, ground_fixture()) if s.kind == 'navigate']
        self.assertEqual(nav[1].data['position'], [.5, .2, 0.])

    def test_path_relative_rotation_uses_incoming_path_tangent(self):
        task = task_fixture()
        task['nodes'][0]['sub_tasks'][0]['actions'] = [dict(type=0, yaw_ref=0, yaw=.1)]
        rotation = next(s for s in compile_task(task, ground_fixture()) if s.kind == 'action')
        self.assertAlmostEqual(rotation.data['path_yaw'], math.atan2(-.2, .5))


if __name__ == '__main__':
    unittest.main()
