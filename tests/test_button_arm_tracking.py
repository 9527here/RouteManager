"""按压轨迹必须服从实际跟踪，不能把插值发完当作到位。"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from l3_robot_contact import L3RobotContact

class Contact(L3RobotContact):
    def __init__(self, rate=.06, native_velocity=.4):
        self.actual=np.zeros(6);self.target=self.actual.copy();self.commands=[]
        self.rate=rate;self.native_velocity=native_velocity;self.steps=0
        self.station=SimpleNamespace(_robot_cancel=False)
        self.velocity_commands=[];self.velocity_indices=[]
        def velocity(v,joint_indices):
            self.velocity_commands.append(np.array(v));self.velocity_indices.append(joint_indices)
        robot=SimpleNamespace(dof_names=['left_arm_1_joint']+[f'right_arm_{i}_joint' for i in range(1,7)]+['front_left_wheel_joint'],
            set_joint_velocity_targets=velocity)
        self.executor=SimpleNamespace(articulation=robot,world=SimpleNamespace(get_rendering_dt=lambda:.02),
            send_joint_command=self.send)
    def send(self, q, **kwargs):
        self.target=np.array(q);self.commands.append(self.target.copy())
    def _arm_feedback(self):
        return self.actual.copy(),np.full(6,self.native_velocity)
    def _contact_step(self):
        self.steps+=1
        self.actual+=np.clip(self.target-self.actual,-self.rate*.02,self.rate*.02)
    def _motion_profile(self):
        return {'effective_joint_speed_limits_rad_s':[.5]*6,'press_tcp_speed_m_s':.02,
                'settle_stable_time_s':.1,'settle_position_tolerance_rad':.005,
                'settle_velocity_tolerance_rad_s':.05}

class TrackingTests(unittest.TestCase):
    def test_slow_actuator_pauses_reference_and_reaches_goal(self):
        c=Contact();goal=np.full(6,.1)
        c._follow_arm_segment(np.zeros(6),goal,20)
        self.assertGreater(c._last_tracking['feedback_wait_frames'],0)
        self.assertLess(c._last_tracking['max_tracking_error_rad'],.05)
        np.testing.assert_array_equal(c.velocity_commands[-1],np.zeros((1,6)))
        c._wait_arm_settled(goal,100)
        self.assertLess(abs(c.actual-goal).max(),.005)
    def test_blocked_actuator_has_bounded_wait_and_holds_actual(self):
        c=Contact(rate=0)
        with self.assertRaisesRegex(RuntimeError,'跟踪受阻'):
            c._follow_arm_segment(np.zeros(6),np.ones(6),100)
        self.assertLess(c.steps,450)
        np.testing.assert_array_equal(c.target,c.actual)
        self.assertLess(max(q.max() for q in c.commands),.05)
        np.testing.assert_array_equal(c.velocity_commands[-1],np.zeros((1,6)))
    def test_native_velocity_bias_does_not_override_stationary_position(self):
        c=Contact(native_velocity=.5)
        c._wait_arm_settled(np.zeros(6),20)
        self.assertTrue(c._last_settle['settled'])
        self.assertEqual(c._last_settle['native_velocity_rad_s'],[.5]*6)
    def test_no_stable_window_is_failure_even_if_final_error_small(self):
        c=Contact()
        with self.assertRaisesRegex(RuntimeError,'未停稳'):
            c._wait_arm_settled(np.zeros(6),2)
        self.assertFalse(c._last_settle['settled'])
    def test_smooth_feedforward_respects_speed_and_only_writes_right_arm(self):
        c=Contact(rate=1.);start=np.zeros(6);goal=np.full(6,.6)
        count=c._segment_frames(start,goal,.02)
        c._follow_arm_segment(start,goal,count)
        self.assertLessEqual(max(abs(v).max() for v in c.velocity_commands),.500001)
        self.assertTrue(all(i==list(range(1,7)) for i in c.velocity_indices))
        np.testing.assert_array_equal(c.velocity_commands[-1],np.zeros((1,6)))

    def test_user_stop_never_sends_remaining_trajectory(self):
        c=Contact();original=c._contact_step
        def step():
            original()
            if c.steps==5:c.station._robot_cancel=True
        c._contact_step=step
        with self.assertRaises(InterruptedError):
            c._follow_arm_segment(np.zeros(6),np.ones(6),100)
        self.assertEqual(c.steps,5)
        self.assertLess(c.target.max(),.02)

if __name__=='__main__':unittest.main()
