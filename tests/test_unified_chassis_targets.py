from threading import Lock
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from power_eval.unified.contract import GROUPS, RIGHT, STEER, WHEELS
from power_eval.unified.ros import Bridge


class ChassisTargetsTest(TestCase):
    def setUp(self):
        names = [*STEER, *WHEELS, RIGHT[0]]
        targets = np.zeros((1, len(names)), dtype=np.float32)
        arm = Mock()
        arm.get_dof_positions.return_value = targets.copy()
        arm.get_dof_velocity_targets.return_value = targets.copy()

        def set_velocity_targets(speed, _):
            arm.get_dof_velocity_targets.return_value = speed.copy()

        arm.set_dof_velocity_targets.side_effect = set_velocity_targets
        self.bridge = b = Bridge.__new__(Bridge)
        b.world = SimpleNamespace(
            arm=arm, ids=np.array([0]), names=names,
            targets=targets, transport={len(names) - 1: 0.0},
        )
        b.lock = Lock()
        b.pending, b.last, b.errors, b.cutoff = {}, {}, {}, {}
        b.indices = {name: i for i, name in enumerate(names)}
        b.bounds = dict.fromkeys(names, (-3.14, 3.14))
        b.speeds = dict.fromkeys(names, 3.0)
        b.timeouts = {"chassis": 0.5}
        b.fence(1_000_000_000, True)
        self.arm = arm

    def command(self, now, steering, wheel):
        msg = JointTrajectory(joint_names=list(GROUPS["chassis"]), points=[
            JointTrajectoryPoint(positions=[steering] * 4 + [0.0] * 4,
                                 velocities=[0.0] * 4 + [wheel] * 4)
        ])
        msg.header.stamp.sec = 1
        with patch("power_eval.unified.ros.time.monotonic", return_value=now):
            self.bridge.receive("chassis", msg)
            return self.bridge.apply()

    def test_parked_heartbeat_keeps_unchanged_targets(self):
        self.command(1.0, 0.05, 0.0)
        self.command(1.4, 0.05, 0.0)
        self.arm.set_dof_position_targets.assert_called_once()
        self.arm.set_dof_velocity_targets.assert_not_called()
        self.assertEqual(self.bridge.counts["chassis"], 2)
        self.assertEqual(self.bridge.last["chassis"], 1.4)

    def test_running_heartbeat_and_watchdog_stop(self):
        self.command(1.0, 0.05, 0.45)
        self.command(1.4, 0.05, 0.45)
        self.assertEqual(self.arm.set_dof_velocity_targets.call_count, 2)
        with patch("power_eval.unified.ros.time.monotonic", return_value=1.7):
            self.bridge.apply()
        self.assertTrue(self.bridge.rolling)
        with patch("power_eval.unified.ros.time.monotonic", return_value=2.0):
            self.bridge.apply()
        self.assertFalse(self.bridge.rolling)
        self.assertEqual(self.arm.set_dof_velocity_targets.call_count, 3)
        np.testing.assert_array_equal(self.arm.get_dof_velocity_targets(), 0.0)

    def test_repeated_commands_still_check_transport_interlock(self):
        self.command(1.0, 0.0, 0.45)
        self.arm.get_dof_positions.return_value[0, -1] = 0.2
        self.assertEqual(self.command(1.1, 0.0, 0.45), "底盘已停车，运输时双臂需要收回")
        self.arm.set_dof_position_targets.assert_called_once()
        np.testing.assert_array_equal(self.arm.get_dof_velocity_targets(), 0.0)
