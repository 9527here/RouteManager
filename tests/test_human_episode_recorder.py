"""用可控的接收时钟验收 5.0 原始流、回放和训练有效性。"""

import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import h5py
import numpy as np

from scripts.human_episode_hdf5 import previous_receive
from scripts.human_episode_recorder import HumanEpisodeRecorder
from scripts.human_episode_replay import validate, replay_frames
from scripts.human_episode_store import read_json, recover
from scripts.human_episode_video import decoded_frames


class Clock:
    ns = 10_000_000_000

    def __call__(self):
        return self.ns

    def at(self, relative):
        self.ns = 10_000_000_000 + relative


class Art:
    dof_names = ['right_arm_1_joint', 'lift_joint', 'right_arm_2_joint']

    def __init__(self):
        self.q = [1.0, 0.23, 2.0]
        self._physics_view = SimpleNamespace(get_dof_position_targets=lambda: [[9.0, 9.0, 9.0]])

    def get_dof_types(self):
        return ['rotation', 'translation', 'rotation']

    def get_joint_positions(self):
        return [self.q]

    def get_joint_velocities(self):
        return [[0.1, 0.2, 0.3]]


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.clock = Clock()
        self.art = Art()
        self.world = SimpleNamespace(current_time=2.0, get_physics_dt=lambda: 1 / 240)
        self.cam = SimpleNamespace(get_rgba=lambda: np.full((4, 5, 4), [62, 127, 196, 255], np.uint8))
        self.executor = SimpleNamespace(
            world=self.world,
            articulation=self.art,
            _cameras={'/Rig/head': self.cam},
            robot_prim_path='/Robot',
        )
        self.executor._link_pose_table = lambda: {
            'right_gripper_base_link': ([1.0, 2.0, 3.0], [0.5, 0.5, -0.5, 0.5]),
            'right_gripper_left_pad_link': ([3.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]),
            'right_gripper_right_pad_link': ([5.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]),
        }

    def start(self, cameras=(), **metadata):
        rec = HumanEpisodeRecorder(
            self.executor, self.root / '回合', 'green', camera_paths=cameras, clock=self.clock
        )
        return rec.start(
            dict(instruction='按下绿色按钮', control_source='program', control_state='active', **metadata)
        )

    def finish(self, rec, end, status='completed', result=None):
        self.clock.at(end)
        return rec.finish(status, {'pass': True} if result is None else result)

    def test_observation_only_and_unknown_sources(self):
        rec = HumanEpisodeRecorder(
            self.executor, self.root / '回合', 'vr_demonstration', clock=self.clock
        ).start()
        self.clock.at(5_000_000)
        self.assertTrue(rec.sample('等待'))
        result = self.finish(rec, 100_000_001, result={'task_outcome': 'unlabeled'})
        self.assertIsNone(result['action_success'])
        self.assertEqual(result['recording_status'], 'completed', result)
        report = validate(rec.episode_path)
        self.assertEqual(report['quality_status'], 'PASS')
        self.assertFalse(report['training_ready'])
        with h5py.File(rec.episode_path, 'r') as h:
            self.assertEqual(
                set(h), {'metadata', 'observation', 'action', 'aligned', 'simulation', 'annotations'}
            )
            self.assertEqual(len(h['annotations']) + len(h['annotations'].attrs), 0)
            m = h['metadata']
            self.assertTrue(m['complete'][()])
            self.assertEqual(json.loads(m.attrs['clock_json'])['origin_monotonic_ns'], 10_000_000_000)
            for key in ('result', 'control_source', 'intervention_status'):
                self.assertEqual(m[key].asstr()[()], 'unknown')
            self.assertNotIn('interventions_json', m)
            self.assertEqual(len(h['action']), 0)
            raw = h['observation/joint_state/right_arm']
            np.testing.assert_array_equal(raw['timestamp_ns'], [5_000_000])
            np.testing.assert_array_equal(raw['source_timestamp_ns'], [2_000_000_000])
            self.assertEqual(
                json.loads(h['observation/joint_state/body'].attrs['definition_json'])['fields'][0]['unit'],
                ['m'],
            )
            self.assertNotIn('joint_effort', raw)
            self.assertNotIn('segments_json', h['aligned'])
            self.assertEqual(read_json(h['simulation'], 'definition_json')['step_ns'], 4_166_667)
            self.assertFalse((self.root / 'videos').exists())
            self.assertEqual(read_json(h['aligned'], 'videos_json'), {})
            self.assertEqual(h['metadata/instruction'].asstr()[()], '执行任务 vr_demonstration')

    def test_dispatch_is_recorded_only_after_native_setter_succeeds(self):
        from robot_manager import RobotManager

        rec = self.start()
        robot = RobotManager.__new__(RobotManager)
        robot.articulation = self.art
        robot._human_collection_runner = SimpleNamespace(recorder=rec)

        def reject(value, joint_indices):
            raise RuntimeError('setter rejected')

        self.art.set_joint_position_targets = reject
        with self.assertRaisesRegex(RuntimeError, 'setter rejected'):
            robot._set_joint_position_targets([[0.9]], [2])
        self.art.set_joint_position_targets = lambda value, joint_indices: self.clock.at(4_000_000)
        robot._set_joint_position_targets([[0.7]], [2])
        rec.sample()
        result = self.finish(rec, 40_000_000)
        self.assertEqual(result['quality_status'], 'PASS', result)
        with h5py.File(rec.episode_path) as h:
            raw = h['action/right_arm_absolute']
            np.testing.assert_array_equal(raw['timestamp_ns'], [4_000_000])
            np.testing.assert_array_equal(raw['valid/action'], [[False, True]])
            self.assertAlmostEqual(raw['action'][0, 1], 0.7)

    def test_equal_receives_partial_masks_expiry_switch_and_fault(self):
        rec = self.start()
        rec.sample()
        rec.dispatched([0, 2], [1.1, 2.1])
        self.clock.at(33_333_333)
        self.world.current_time = 3.0
        self.art.q = [float('nan'), 0.0, 4.0]
        rec.sample()
        rec.dispatched([0, 2], [3.1, 4.1])
        rec.dispatched([2], [5.1])
        self.clock.at(60_000_000)
        rec.control('program', 'failed')
        self.clock.at(80_000_000)
        rec.control('policy', 'active')
        self.clock.at(90_000_000)
        self.world.current_time = 4.0
        self.art.q = [5.0, 0.0, 6.0]
        rec.sample()
        self.clock.at(110_000_000)
        rec.dispatched([0, 2], [7.0, 8.0])
        self.clock.at(150_000_000)
        rec.control('teleoperation', 'active')
        rec.dispatched([0, 2], [9.0, 10.0])
        result = self.finish(rec, 205_000_000)
        self.assertEqual(result['quality_status'], 'PASS', result)
        self.assertEqual(result['control_source'], 'mixed')
        with h5py.File(rec.episode_path) as h:
            a = h['aligned']
            np.testing.assert_array_equal(
                a['timestamp_ns'], [0, 33333333, 66666666, 100000000, 133333333, 166666666, 200000000]
            )
            np.testing.assert_array_equal(
                a['source_indices/action/right_arm_absolute'], [0, 2, -1, -1, 3, 4, 4]
            )
            np.testing.assert_array_equal(
                a['source_indices/observation/joint_state/right_arm'], [0, 1, 1, 2, 2, 2, -1]
            )
            np.testing.assert_array_equal(a['valid/observation.state'][1], [False, True])
            np.testing.assert_allclose(a['action'][1], [0.0, 5.1])
            np.testing.assert_allclose(a['observation.state'][1], [0.0, 4.0])
            self.assertTrue(np.isnan(h['observation/joint_state/right_arm/joint_position'][1, 0]))
            self.assertEqual(a['observation.state'].dtype, np.float32)
            np.testing.assert_array_equal(a['training_valid'], [1, 0, 0, 0, 1, 1, 0])
            self.assertEqual(
                [(s['start_frame'], s['end_frame']) for s in map(json.loads, a['segments_json'].asstr()[:])],
                [(0, 1), (4, 5), (5, 6)],
            )
        self.assertEqual(len(list(replay_frames(rec.episode_path))), 7)
        np.testing.assert_array_equal(
            previous_receive(np.array([0]), np.array([100000000, 100000001]), 100000000), [0, -1]
        )

    def test_actual_rgb_video_stats_and_unknown_tcp(self):
        rec = self.start(['/Rig/head'])
        self.assertTrue(rec.sample(rendered=False))
        self.clock.at(30_000_000)
        self.world.current_time += 0.04
        rec.sample(rendered=True)
        rec.dispatched([0, 2], [10.0, 20.0])
        self.clock.at(80_000_000)
        self.cam.get_rgba = lambda: np.full((4, 5, 4), [140, 25, 150, 255], np.uint8)
        self.world.current_time += 0.06
        rec.control('policy', 'active')
        rec.sample(rendered=True)
        rec.dispatched([0, 2], [20.0, 30.0])
        result = self.finish(rec, 220_000_000)
        self.assertEqual(result['quality_status'], 'PASS', result)
        self.assertEqual(validate(rec.episode_path)['segments'], [(1, 3), (3, 6)])
        with h5py.File(rec.episode_path) as h:
            a = h['aligned']
            pose = h['observation/end_effector/right_arm']
            cam = h['observation/images/head/rgb']
            np.testing.assert_array_equal(pose['flange/orientation'][0], [0.5, -0.5, 0.5, 0.5])
            np.testing.assert_array_equal(pose['tcp/position'][0], [4.0, 0.0, 0.0])
            self.assertFalse(pose['tcp/valid/pose'][:].any())
            self.assertEqual(json.loads(pose['tcp'].attrs['calibration_json'])['status'], 'unknown')
            self.assertEqual(json.loads(cam.attrs['calibration_json'])['camera_frame'], '/Rig/head')
            np.testing.assert_array_equal(cam['source_timestamp_ns'], [-1, -1])
            np.testing.assert_array_equal(cam['timestamp_ns'], [30_000_000, 80_000_000])
            key = 'observation.images.head'
            video = read_json(a, 'videos_json')[key]
            self.assertEqual(video['frame_count'], 7)
            pixels = np.stack(list(decoded_frames(self.root / video['asset']['uri'], 5, 4))) / 255.0
            self.assertEqual(pixels[0].max(), 0.0)
            self.assertEqual(pixels[-1].max(), 0.0)
            for segment in map(json.loads, a['segments_json'].asstr()[:]):
                stats = segment['video_stats'][key]
                frames = pixels[segment['start_frame'] : segment['end_frame']]
                for name in ('min', 'max', 'mean', 'std'):
                    np.testing.assert_allclose(
                        np.asarray(stats[name])[:, 0, 0], getattr(frames, name)(axis=(0, 1, 2)), atol=1e-7
                    )
                self.assertEqual(stats['count'], [len(frames)])

    def test_invalid_capture_continues_observing_and_seals_failure_separately(self):
        rec = self.start(['/Rig/head'])
        self.cam.get_rgba = lambda: np.zeros((4, 5, 4), np.uint8)
        rec.sample(rendered=True)
        self.clock.at(40_000_000)
        self.world.current_time = 1.0
        self.cam.get_rgba = lambda: np.full((4, 5, 4), 127, np.uint8)
        rec.sample(rendered=True)
        result = self.finish(rec, 80_000_000)
        self.assertTrue(result['action_success'])
        self.assertEqual(result['quality_status'], 'INVALID')
        self.assertTrue(any('倒退' in e for e in result['errors']))
        self.assertTrue(any('全黑' in e for e in result['errors']))
        with h5py.File(rec.episode_path) as h:
            self.assertTrue(h['metadata/complete'][()])
            np.testing.assert_array_equal(h['observation/images/head/rgb/valid/rgb'], [False, True])
            self.assertEqual(len(h['observation/joint_state/right_arm/timestamp_ns']), 2)
            self.assertNotIn('segments_json', h['aligned'])
        self.assertFalse(validate(rec.episode_path)['training_ready'])

    def test_missing_selected_camera_and_no_action_task_failure(self):
        rec = self.start(['/Rig/head'])
        rec.sample()
        result = self.finish(rec, 50_000_000, 'failed', {'success': False})
        self.assertEqual(result['task_result'], 'failure')
        self.assertEqual(result['quality_status'], 'INVALID')
        self.assertFalse((self.root / 'videos').exists())
        with h5py.File(rec.episode_path) as h:
            self.assertNotIn('images', h['observation'])
            self.assertFalse(h['aligned/valid/observation.images.head'][:].any())
        self.assertFalse(validate(rec.episode_path)['training_ready'])

    def test_encoder_failure_preserves_source_and_is_not_a_commit(self):
        rec = self.start(['/Rig/head'])
        rec.sample(rendered=True)
        with patch('scripts.human_episode_hdf5.encode', side_effect=OSError('encoder failed')):
            report = self.finish(rec, 50_000_000)
        self.assertEqual(report['recording_status'], 'failed')
        self.assertFalse(rec.episode_path.exists())
        self.assertEqual((self.root / 'manifests/episodes.jsonl').read_text(), '')
        with self.assertRaises(FileExistsError):
            self.start()
        recovered = recover(self.root, '回合')
        with h5py.File(next(recovered.rglob('source_pixels.h5'))) as h:
            self.assertEqual(h['head'][0, 0, 0].tolist(), [62, 127, 196])
        other = self.start()
        with self.assertRaises(BlockingIOError):
            recover(self.root, '回合')
        other.discard()
        self.assertFalse(list((self.root / 'episodes').iterdir()))

    def test_change_of_joint_order_and_absent_camera_fail_closed(self):
        with self.assertRaisesRegex(ValueError, '未注册'):
            self.start(['/missing'])
        rec = self.start()
        rec.sample()
        self.clock.at(50_000_000)
        self.world.current_time += 0.05
        self.art.dof_names = list(reversed(self.art.dof_names))
        self.assertFalse(rec.sample())
        self.assertEqual(self.finish(rec, 60_000_000)['quality_status'], 'INVALID')
        with self.assertRaises(FileExistsError):
            self.start()
