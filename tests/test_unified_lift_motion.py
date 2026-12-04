from threading import Lock
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from power_eval.unified.contract import LEFT, LIFT, RIGHT
from power_eval.unified.lift_motion import LiftLimits, LiftMotion
from power_eval.unified.ros import Bridge


DT = 1 / 60
LIMITS = LiftLimits()


class LiftMotionTest(TestCase):
    def assert_motion_limits(self, motion):
        for _ in range(300):
            previous = motion.velocity
            position = motion.step()
            self.assertLessEqual(abs(motion.velocity), LIMITS.speed + 1e-9)
            self.assertLessEqual(abs(motion.velocity - previous), LIMITS.acceleration * DT + 1e-9)
            self.assertLessEqual(position, 0.0)
            self.assertGreaterEqual(position, -0.48)
        self.assertEqual(position, motion.goal)
        self.assertEqual(motion.velocity, 0.0)

    def test_soft_stop_at_both_limits(self):
        for start, goal in ((-0.32, 0.0), (-0.48, 0.0), (0.0, -0.48)):
            with self.subTest(start=start, goal=goal):
                self.assert_motion_limits(LiftMotion(start, goal, DT, LIMITS))

    def test_retargeting_while_braking_does_not_cross_a_limit(self):
        motion = LiftMotion(-0.48, 0.0, DT, LIMITS)
        for _ in range(195):
            motion.step()
        self.assertGreater(motion.velocity, 0.0)
        self.assertGreater(motion.position, -0.05)
        motion.goal = -0.48
        self.assert_motion_limits(motion)


class LiftBridgeTest(TestCase):
    def setUp(self):
        names = [*LIFT, LEFT[4], RIGHT[4]]
        initial = np.array([[-0.32, -1.57, 1.57]], dtype=np.float32)
        self.arm = Mock(get_dof_positions=Mock(return_value=initial.copy()))
        self.bridge = bridge = Bridge.__new__(Bridge)
        bridge.world = SimpleNamespace(arm=self.arm, ids=[0], names=names, targets=initial.copy())
        bridge.lock = Lock()
        bridge.pending, bridge.last, bridge.errors, bridge.cutoff = {}, {}, {}, {}
        bridge.timeouts = {"lift": 0.5}
        bridge.indices = {name: i for i, name in enumerate(names)}
        bridge.bounds, bridge.speeds = {LIFT[0]: (-0.48, 0.0)}, {}
        bridge.physics_dt, bridge.lift_limits = DT, LIMITS
        bridge.fence(1_000_000_000, True)

    def update(self, now, goal=None, advance=True):
        with patch("power_eval.unified.ros.time.monotonic", return_value=now):
            if goal is not None:
                msg = JointTrajectory(joint_names=list(LIFT), points=[JointTrajectoryPoint(positions=[goal])])
                msg.header.stamp.sec = 1
                self.bridge.receive("lift", msg)
            self.bridge.apply(advance=advance)
        return self.bridge.world.targets[0, 0]

    def test_heartbeat_preserves_velocity_expiry_holds_actual(self):
        arms = self.bridge.world.targets[0, 1:].copy()
        initial = self.update(1.0, 0.0, advance=False)
        self.arm.set_dof_position_targets.assert_not_called()
        first_step = self.update(1.1)
        second_step = self.update(1.4, 0.0)
        self.assertGreater(first_step, initial)
        self.assertGreater(second_step - first_step, first_step - initial)
        self.assertGreater(self.update(1.8), second_step)
        self.arm.get_dof_positions.return_value[0, 0] = -0.31
        held = self.update(2.0)
        self.assertAlmostEqual(held, -0.31)
        self.assertEqual(self.update(2.1), held)
        self.assertNotIn("lift", self.bridge.last)
        np.testing.assert_array_equal(self.bridge.world.targets[0, 1:], arms)
        self.arm.set_dof_velocity_targets.assert_not_called()

    def test_episode_fence_discards_lift_goal(self):
        target = self.update(1.0, 0.0)
        self.bridge.fence(2_000_000_000, True)
        self.assertEqual(self.update(1.1, 0.0), target)
        self.assertIsNone(self.bridge.lift_motion)
