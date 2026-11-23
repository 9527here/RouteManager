import copy
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation
from scripts.vr_input import PoseReceiver
from scripts.vr_retarget import Clutch, XR_TO_ROBOT, align, step_ik
import arm_kin


def packet(seq=0, stamp=100):
    controller = {'pose': [.2, 1.2, -.4, 0., 0., 0., 1.], 'valid': True,
                  'grip': 0., 'trigger': .5, 'axis': [0., 0.]}
    return {'schema': 'xr_pose_v1', 'session': 'test', 'seq': seq, 'source_timestamp_ns': stamp,
            'source': 'synthetic_validation', 'head': {'pose': [0., 1.6, 0., 0., 0., 0., 1.], 'valid': True},
            'controllers': {'left': copy.deepcopy(controller), 'right': copy.deepcopy(controller)}}


class InputTests(unittest.TestCase):
    def test_base_command_cannot_compete_with_vr_arm_ownership(self):
        from robot_manager import RobotManager
        executor = SimpleNamespace(_require_robot=lambda: None, _vr_teaching=SimpleNamespace(enabled=True))
        with self.assertRaisesRegex(RuntimeError, '暂停示教'):
            RobotManager.set_base_velocity(executor, .1, .0)
    def test_recording_before_enable_survives_pause_and_fault_and_can_discard(self):
        import gzip
        import h5py
        from scripts.human_episode_replay import validate
        from scripts.vr_teaching_runtime import VRTeaching

        teaching=VRTeaching.__new__(VRTeaching)
        teaching.receiver=PoseReceiver()
        teaching.recorder=teaching.mapping=teaching.contact_body=None
        teaching.scale=.7
        teaching.rotation=True
        teaching.enabled=teaching.suspended=False
        teaching.clutches={}
        teaching.owned=set()
        teaching.metrics={}
        art=SimpleNamespace(dof_names=['right_arm_1_joint'],get_dof_types=lambda:['rotation'],
                            get_joint_positions=lambda:[[.3]],get_joint_velocities=lambda:[[0.]])
        teaching.executor=SimpleNamespace(world=SimpleNamespace(current_time=0.),articulation=art,_cameras={})
        with tempfile.TemporaryDirectory() as tmp:
            teaching.output=Path(tmp)
            teaching.start_recording()
            teaching.receiver.ingest(json.dumps(packet()).encode())
            teaching.sample(False)
            teaching.disable('输入冻结',hold=False,state='failed')
            teaching.set_suspended(True)
            teaching.executor.world.current_time=.1
            teaching.sample(False)
            # 同一 seq 被拒绝；真实丢样影响质量，停止控制仍可读后续观测。
            teaching.receiver.ingest(json.dumps(packet()).encode())
            result=teaching.finish_recording()
            self.assertIsNone(teaching.recorder)
            self.assertEqual(result['sample_count'],2)
            self.assertEqual(result['task_result'],'unknown')
            self.assertEqual(result['quality_status'],'INVALID')
            self.assertEqual(result['quality']['dropped_samples'],1)
            self.assertFalse(validate(result['episode_path'])['training_ready'])
            with h5py.File(result['episode_path']) as h:
                sim=json.loads(h['simulation/definition_json'].asstr()[()])
                self.assertTrue(sim['realized']['validation_only'])
                self.assertEqual(h['metadata/control_source'].asstr()[()],'unknown')
                with gzip.open(Path(tmp)/sim['assets'][0]['uri'],'rt') as f:
                    packets=[r for r in map(json.loads,f) if r['type']=='xr_received']
                    self.assertEqual([r['data']['source_timestamp_ns'] for r in packets],[100])
            teaching.start_recording()
            self.assertEqual(teaching.finish_recording(discard=True)['status'],'discarded')
            self.assertEqual(len(list((Path(tmp)/'episodes').glob('*.hdf5'))),1)

    def test_heartbeat_does_not_refresh_frozen_sdk_timestamp(self):
        now = [0.]
        r = PoseReceiver(clock=lambda: now[0])
        r.ingest(json.dumps(packet()).encode())
        now[0] = .3
        r.ingest(json.dumps(packet(1)).encode())
        p, stats = r.snapshot()
        self.assertEqual(stats['frame_age_s'], 0.)
        self.assertEqual(stats['source_age_s'], .3)
        r.ingest(json.dumps(packet(2, 101)).encode())
        self.assertEqual(r.snapshot()[1]['source_age_s'], 0.)

    def test_invalid_pose_replay_and_nonfinite_data_do_not_replace_latest(self):
        r = PoseReceiver()
        r.ingest(json.dumps(packet(3)).encode())
        for invalid in (packet(2), packet(3), packet(4, 99)):
            r.ingest(json.dumps(invalid).encode())
        invalid = packet(4, 101)
        invalid['controllers']['left']['pose'][3:] = [0, 0, 0, 0]
        r.ingest(json.dumps(invalid).encode())
        invalid['controllers']['left']['pose'][0] = float('nan')
        r.ingest(json.dumps(invalid).encode())
        self.assertEqual(r.snapshot()[0]['seq'], 3)
        self.assertEqual(r.snapshot()[1]['dropped'], 5)


class MappingTests(unittest.TestCase):
    def test_grip_press_settle_absorbs_initial_hand_wobble(self):
        now = [0.]
        clutch = Clutch(settle_s=.15, clock=lambda: now[0])
        c = packet()['controllers']['left']
        clutch.update(c, np.zeros(3), np.eye(3), .4, XR_TO_ROBOT, .7)
        c['grip'] = 1.
        clutch.update(c, np.zeros(3), np.eye(3), .4, XR_TO_ROBOT, .7)
        now[0] = .1
        c['pose'][0] += .02
        np.testing.assert_allclose(clutch.update(c, np.zeros(3), np.eye(3), .4, XR_TO_ROBOT, .7)[0], np.zeros(3))
        now[0] = .2
        c['pose'][0] += .01
        np.testing.assert_allclose(clutch.update(c, np.zeros(3), np.eye(3), .4, XR_TO_ROBOT, .7)[0], [0, -.007, 0], atol=1e-9)
    def test_relocalization_resets_clutch_instead_of_reusing_old_anchor(self):
        c = packet()['controllers']['left']
        clutch = Clutch()
        clutch.update(c, np.zeros(3), np.eye(3), .5, XR_TO_ROBOT, .7)
        c['grip'] = .9
        clutch.update(c, np.zeros(3), np.eye(3), .5, XR_TO_ROBOT, .7)
        c['pose'][0] += .2
        with self.assertRaisesRegex(ValueError, '重定位'):
            clutch.update(c, np.zeros(3), np.eye(3), .5, XR_TO_ROBOT, .7)
        self.assertIsNone(clutch.update(c, np.zeros(3), np.eye(3), .5, XR_TO_ROBOT, .7))
    def test_axes_and_yaw_alignment(self):
        np.testing.assert_allclose(XR_TO_ROBOT @ [0, 0, -1], [1, 0, 0])
        np.testing.assert_allclose(XR_TO_ROBOT @ [0, 1, 0], [0, 0, 1])
        np.testing.assert_allclose(XR_TO_ROBOT @ [1, 0, 0], [0, -1, 0])
        robot = Rotation.from_rotvec([0., 0., .7]).as_matrix()
        mapping = align([0, 0, 0, 0, 0, 0, 1], robot)
        np.testing.assert_allclose(mapping @ [0, 0, -1], robot @ [1, 0, 0], atol=1e-9)

    def test_engage_is_continuous_and_reset_requires_release(self):
        clutch = Clutch()
        c = packet()['controllers']['left']
        x, R = np.array([.5, .1, .8]), Rotation.from_euler('xyz', [.1, .2, .3]).as_matrix()
        c['grip'] = .9
        self.assertIsNone(clutch.update(c, x, R, .4, XR_TO_ROBOT, .7))
        c['grip'] = 0.
        clutch.update(c, x, R, .4, XR_TO_ROBOT, .7)
        c['grip'] = .9
        first = clutch.update(c, x, R, .4, XR_TO_ROBOT, .7)
        np.testing.assert_allclose(first[0], x)
        np.testing.assert_allclose(first[1], R)
        self.assertAlmostEqual(first[2], .4)
        c['pose'][0] += .02
        moved = clutch.update(c, x, R, .4, XR_TO_ROBOT, .7)
        np.testing.assert_allclose(moved[0]-x, [0., -.014, 0.], atol=1e-9)
        c['pose'][3:] = [0, 0, 0, -1]
        np.testing.assert_allclose(clutch.update(c, x, R, .4, XR_TO_ROBOT, .7)[1], R)
        clutch.reset()
        self.assertIsNone(clutch.update(c, x, R, .4, XR_TO_ROBOT, .7))

    def test_orientation_uses_relative_rotation_in_world_frame(self):
        c = packet()['controllers']['left']
        clutch = Clutch()
        x, R = np.zeros(3), Rotation.from_euler('y', .7).as_matrix()
        clutch.update(c, x, R, .5, XR_TO_ROBOT, 1.)
        c['grip'] = 1.
        clutch.update(c, x, R, .5, XR_TO_ROBOT, 1.)
        c['pose'][3:] = Rotation.from_euler('y', .2).as_quat().tolist()
        expected = Rotation.from_euler('z', .2).as_matrix() @ R
        np.testing.assert_allclose(clutch.update(c, x, R, .5, XR_TO_ROBOT, 1.)[1], expected, atol=1e-9)

    def test_model_ik_step_respects_velocity_and_reduces_pose_error(self):
        root = Path(__file__).resolve().parents[1]
        path = Path(json.loads((root/'config.json').read_text())['robot']['presets']['v3_ctag2f120_rm65']['urdf_path'])
        if not path.is_file():
            self.skipTest('缺少实际 RM65 URDF')
        for side in ('left', 'right'):
            chain = arm_kin.load_chain(path, side+'_arm_base_link', side+'_gripper_base_link')
            limits = arm_kin.joint_limits(chain)
            q = np.clip(np.array([.1, -.6, 1., .1, .2, .1]), limits[:,0]+.1, limits[:,1]-.1)
            desired_q = q + .03*np.array([1, -1, .5, .5, -.5, 1])
            desired_R, desired_p = arm_kin.fk(chain, desired_q)
            offset = np.array([0., 0., .1])
            target = (desired_p+desired_R@offset, desired_R)
            candidate, _ = step_ik(chain, q, limits, np.eye(3), np.zeros(3), offset, target, .02)
            self.assertLessEqual(np.max(abs(candidate-q)), .016+1e-10)
            def error(value):
                R, p = arm_kin.fk(chain, value)
                return np.linalg.norm(target[0]-p-R@offset)+.3*np.linalg.norm(Rotation.from_matrix(target[1]@R.T).as_rotvec())
            self.assertLess(error(candidate), error(q))


if __name__ == '__main__':
    unittest.main()
