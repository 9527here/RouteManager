import math
from threading import Lock
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
from sensor_msgs.msg import JointState

from power_eval.unified.contract import GROUPS, LEFT, RIGHT
from power_eval.unified.lan import topic_types
from power_eval.unified.ros import Bridge


class LeftArmTest(TestCase):
    def setUp(self):
        names = [*LEFT, *RIGHT, *GROUPS["left_gripper"], *GROUPS["gripper"]]
        targets = np.zeros((1, len(names)))
        arm = Mock(get_dof_positions=Mock(return_value=targets.copy()))
        self.bridge = Bridge.__new__(Bridge)
        bridge = self.bridge
        bridge.world = SimpleNamespace(arm=arm, ids=[0], names=names, targets=targets)
        bridge.lock = Lock()
        bridge.pending, bridge.last, bridge.errors, bridge.cutoff = {}, {}, {}, {}
        bridge.indices = {name: i for i, name in enumerate(names)}
        bridge.bounds = dict.fromkeys(names, (-1.0, 1.0))
        bridge.timeouts = dict.fromkeys(GROUPS, 3.0)
        bridge.grip = {"c_m": 0.0, "radius_m": 0.14, "phase_rad": 0.0,
                       "q_max_rad": 1.0, "opening_max_m": 0.11}
        bridge.fence(1_000_000_000, True)

    def command(self, group, names, values, now=1.0):
        msg = JointState(name=names, position=values)
        msg.header.stamp.sec = 1
        with patch("power_eval.unified.ros.time.monotonic", return_value=now):
            self.bridge.receive(group, msg)
            return self.bridge.apply()

    def test_topics_and_named_positions(self):
        advertised = topic_types(True)["sim_subscribes"]
        for leaf in ("joint_states", "gripper"):
            topic = f"/rm65_robot/sim/left_arm/control/{leaf}"
            self.assertEqual(advertised[topic], "sensor_msgs/msg/JointState")
        self.assertEqual(self.command("left_arm", [LEFT[5], LEFT[0]], [0.5, -0.2]), "")
        self.assertIn("关节名非法", self.command("left_arm", [RIGHT[0]], [0.1]))
        self.assertIn("越限", self.command("left_arm", [LEFT[0]], [1.1]))
        q = self.bridge.world.targets[0]
        np.testing.assert_array_equal(q[:6], [-0.2, 0.0, 0.0, 0.0, 0.0, 0.5])
        np.testing.assert_array_equal(q[6:], 0.0)

    def test_grippers_and_watchdogs_are_independent(self):
        self.command("left_gripper", ["gripper"], [0.07])
        self.command("gripper", ["gripper"], [0.05], now=2.0)
        index = self.bridge.indices
        targets = self.bridge.world.targets[0]
        self.assertAlmostEqual(targets[index["left_gripper_joint"]], math.asin(0.5))
        self.assertAlmostEqual(targets[index["right_gripper_joint"]], math.asin(0.05 / 0.14))
        with patch("power_eval.unified.ros.time.monotonic", return_value=4.1):
            self.bridge.apply()
        self.assertEqual(targets[index["left_gripper_joint"]], 0)
        self.assertAlmostEqual(targets[index["right_gripper_joint"]], math.asin(0.05 / 0.14))
        self.assertNotIn("left_gripper", self.bridge.last)
        self.assertIn("gripper", self.bridge.last)
