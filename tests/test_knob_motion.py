"""旋钮整段连续转动及接触失败的行为回归。"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
from knob_motion import JointArc, follow_arc, grip_reference_step, solve_knob_pose, split_turn_segments


def point(angle):
    return {'angle': angle, 'q': [np.deg2rad(angle), 0., 0., 0., 0., 0.]}


def contact_report(loaded=True):
    return {'available': True, 'read_succeeded': True, 'load_verifiable': loaded,
            'left_pad_load_bearing': loaded, 'right_pad_load_bearing': loaded,
            'left_pad_normal_impulse_Ns': .001 if loaded else 0.,
            'right_pad_normal_impulse_Ns': .001 if loaded else 0.,
            'unexpected_robot_normal_impulse_Ns': 0., 'events': []}


class Quaternion:
    def __init__(self, angle):
        self.value = Rotation.from_rotvec([angle, 0., 0.]).as_quat()
    def GetReal(self): return self.value[3]
    def GetImaginary(self): return self.value[:3]


class Contact:
    def __init__(self):
        self.actual = np.zeros(6)
        self.target = self.actual.copy()
        self.commands = []
        self.velocities = []
        self.knob_trace = []
        self._robot_cancel = False
        self.output = Path('/nonexistent/knob-test')
        self.steps = 0
        self.stop_at = None
        self.advance_time = True
        self.blocked = False
        world = SimpleNamespace(current_time=0., get_rendering_dt=lambda: .02)
        self.executor = SimpleNamespace(world=world, robot_prim_path='/humanoid',
                                        send_joint_command=self.send)
        self.probe = SimpleNamespace(stage=None, _pose=lambda path: (None, Quaternion(self.actual[0])))
    def send(self, q, **kwargs):
        self.target = np.asarray(q)
        self.commands.append(self.target.copy())
    def _motion_profile(self):
        return {'effective_joint_speed_limits_rad_s': [.5]*6, 'arm_reference_acceleration_rad_s2': .6,
                'tracking_gate_rad': .02, 'tracking_catchup_timeout_s': 8.}
    def _arm_feedback(self): return self.actual.copy(), np.zeros(6)
    def _set_arm_velocity(self, value): self.velocities.append(np.asarray(value).copy())
    def _contact_step(self):
        if not self.blocked: self.actual = self.target.copy()
        if self.advance_time: self.executor.world.current_time += .02
        self.steps += 1
        if self.stop_at == self.steps: self._robot_cancel = True
    def write(self, name, data): self.saved = (name, list(data))


class KnobMotionTests(unittest.TestCase):
    def test_loaded_grip_maintains_contact_without_exceeding_penetration_budget(self):
        physics_dt=1/240
        contacts=contact_report();contacts.update(left_pad_normal_impulse_Ns=.5*physics_dt,
                                                   right_pad_normal_impulse_Ns=1.5*physics_dt)
        target,forces,depth=grip_reference_step(70.,contacts,physics_dt,1/60,True)
        self.assertEqual(target,69.)
        self.assertAlmostEqual(min(forces),.5)
        contacts.update(left_pad_normal_impulse_Ns=1.5*physics_dt)
        target,_,_=grip_reference_step(70.,contacts,physics_dt,1/60,True)
        self.assertEqual(target,70.)
        contacts['events']=[{'samples':[{'normal_impulse_magnitude_Ns':.001,'separation_m':-.0006}]}]
        with self.assertRaisesRegex(RuntimeError,'0.5毫米'):
            grip_reference_step(70.,contacts,physics_dt,1/60,True)
        with self.assertRaisesRegex(RuntimeError,'夹爪位置反馈'):
            grip_reference_step(float('nan'),contact_report(),physics_dt,1/60,True)

    def test_inverse_kinematics_keeps_the_measured_elbow_branch(self):
        # 同一末端位置有肘关节正、负两个解，跟踪正分支时不得跳到负解。
        def fk(chain, q, arm_rotation, arm_base):
            return np.array([q[2]**2, q[0], q[1]]), np.eye(3)
        limits = np.array([[-2., 2.]] * 6)
        seed = np.array([0., 0., .4, 0., 0., 0.])
        with patch('arm_kin.ee_world', side_effect=fk):
            for x in [.09, .04, .01, .04, .09]:
                q = solve_knob_pose(None, np.eye(3), np.zeros(3), limits,
                                    np.array([x, 0., 0.]), np.eye(3), seed, 1)
                self.assertGreaterEqual(q[2], 0.)
                self.assertAlmostEqual(q[2]**2, x, delta=.001)
                seed = q

    def test_intermediate_points_do_not_stop_and_speed_is_bounded(self):
        arc = JointArc(np.zeros(6), [point(10), point(20)], 0., .02, [.5]*6, .6)
        samples = np.array([arc.sample(x)[0] for x in np.linspace(0, arc.frames, 4001)])
        velocities = np.diff(samples, axis=0) / (arc.frames*.02/4000)
        self.assertLessEqual(float(np.max(abs(velocities))), .5)
        self.assertLessEqual(float(np.max(abs(np.diff(velocities, axis=0)))) / (arc.frames*.02/4000), .6)
        # u=0.5 crosses the 10° intermediate point; neither side stalls there.
        self.assertGreater(velocities[1999, 0], .01)
        self.assertGreater(velocities[2000, 0], .01)
        self.assertAlmostEqual(float(samples[-1, 0]), np.deg2rad(20), places=8)
        self.assertLess(abs(velocities[2000, 0]-velocities[1999, 0]), .001)

    def test_groups_stop_only_at_real_direction_changes(self):
        rows = [point(x) for x in [3, 6, 30, 27, 0, -3, -30, -27, 0]]
        self.assertEqual([len(x) for x in split_turn_segments(rows)], [3, 2, 2, 2])
        with self.assertRaises(ValueError): split_turn_segments([point(3)])
        with self.assertRaisesRegex(RuntimeError, '分支跳变'):
            JointArc(np.zeros(6), [point(30)], 0., .02, [.5]*6, .6)

    def test_real_feedback_and_bilateral_load_throughout_arc(self):
        c = Contact()
        with patch('valve_feedback._contacts', return_value=contact_report()):
            result = follow_arc(c, [point(10), point(20)], Rotation.identity(), '/knob', {})
        self.assertAlmostEqual(result['actual'], 20., places=5)
        self.assertTrue(all(row['both_loaded'] for row in c.knob_trace))
        self.assertEqual(result['executed_frames'], len(c.knob_trace))
        self.assertLessEqual(max(abs(v).max() for v in c.velocities), .5005)
        np.testing.assert_array_equal(c.velocities[-1], np.zeros(6))

    def test_lost_contact_and_stop_do_not_complete_remaining_motion(self):
        c = Contact()
        with patch('valve_feedback._contacts', side_effect=lambda *a: contact_report(c.steps < 4)):
            with self.assertRaisesRegex(RuntimeError, '失载'):
                follow_arc(c, [point(10), point(20)], Rotation.identity(), '/knob', {})
        self.assertLess(c.actual[0], np.deg2rad(20))
        np.testing.assert_array_equal(c.velocities[-1], np.zeros(6))
        c = Contact(); c.stop_at = 5
        with patch('valve_feedback._contacts', return_value=contact_report()):
            with self.assertRaises(InterruptedError):
                follow_arc(c, [point(10), point(20)], Rotation.identity(), '/knob', {})
        self.assertEqual(c.steps, 5)
        self.assertLess(c.actual[0], np.deg2rad(20))
        np.testing.assert_array_equal(c.velocities[-1], np.zeros(6))

    def test_paused_simulation_stops_before_next_command(self):
        c = Contact(); c.advance_time = False
        with patch('valve_feedback._contacts', return_value=contact_report()):
            with self.assertRaisesRegex(RuntimeError, '未推进'):
                follow_arc(c, [point(10), point(20)], Rotation.identity(), '/knob', {})
        self.assertEqual(len(c.commands), 1)
        np.testing.assert_array_equal(c.velocities[-1], np.zeros(6))

    def test_invalid_contact_report_and_wrong_direction_are_rejected(self):
        c = Contact(); invalid = contact_report(); invalid['read_succeeded'] = False
        with patch('valve_feedback._contacts', return_value=invalid):
            with self.assertRaisesRegex(RuntimeError, '接触读取失败'):
                follow_arc(c, [point(10), point(20)], Rotation.identity(), '/knob', {})
        np.testing.assert_array_equal(c.velocities[-1], np.zeros(6))
        c = Contact(); c.probe._pose = lambda path: (None, Quaternion(-c.actual[0]))
        with patch('valve_feedback._contacts', return_value=contact_report()):
            with self.assertRaisesRegex(RuntimeError, '方向相反'):
                follow_arc(c, [point(10), point(20)], Rotation.identity(), '/knob', {})
        self.assertLess(c.actual[0], np.deg2rad(20))

    def test_blocked_arm_does_not_send_the_rest_of_the_arc(self):
        c = Contact(); c.blocked = True
        with patch('valve_feedback._contacts', return_value=contact_report()):
            with self.assertRaisesRegex(RuntimeError, '跟踪受阻'):
                follow_arc(c, [point(10), point(20)], Rotation.identity(), '/knob', {})
        self.assertLess(max(q[0] for q in c.commands), .05)
        np.testing.assert_array_equal(c.velocities[-1], np.zeros(6))

    def test_invalid_tensor_view_is_not_written_during_cleanup(self):
        c=Contact()
        def fail_step():
            c.executor._physics_view_fault='Tensor视图失效'
            raise RuntimeError('Tensor视图失效')
        c._contact_step=fail_step
        with patch('valve_feedback._contacts',return_value=contact_report()):
            with self.assertRaisesRegex(RuntimeError,'Tensor视图失效'):
                follow_arc(c,[point(10),point(20)],Rotation.identity(),'/knob',{})
        self.assertEqual(len(c.velocities),2) # 初始零速与失效前一次前馈，不再写失效视图。


if __name__ == '__main__': unittest.main()
