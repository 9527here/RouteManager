"""模拟跨通道乱序、漏帧和重传，防止交给模型的观测跨越物理时刻。"""

import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from power_eval.unified.agent_cameras import CameraGroupReader


class TestAgentCameraGroups(unittest.TestCase):
    def setUp(self):
        self.camera = {
            role: {"width": 2, "height": 1, "publishing": True, "depth": role in ("head", "chest", "left_wrist", "right_wrist")}
            for role in ("head", "left", "right", "rear", "chest", "left_wrist", "right_wrist")
        }
        modules = {
            "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
            "sensor_msgs.msg": SimpleNamespace(Image=object),
        }
        with patch.dict(sys.modules, modules):
            self.reader = CameraGroupReader(Mock(), Mock(), self.camera)

    def deliver(self, stamp, role, kind, encoding=None):
        rgb = kind == "rgb"
        pixels = np.full((1, 2, 3), stamp, dtype="u1") if rgb else np.array([[stamp, np.nan]], dtype="<f4")
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id=role + "_optical", stamp=SimpleNamespace(sec=0, nanosec=stamp)),
            width=2, height=1, encoding=encoding or ("rgb8" if rgb else "32FC1"), is_bigendian=0,
            step=pixels.nbytes, data=bytearray(pixels.tobytes()),
        )
        self.reader._receive(msg, role, kind, self.camera[role])

    def test_interleaved_stamps_and_duplicate(self):
        missing = ("right_wrist", "depth")
        for role, kind in self.reader.channels - {missing}:
            self.deliver(1, role, kind)
        self.deliver(2, *missing)
        self.assertFalse(self.reader.ready)
        self.deliver(1, *missing)
        first = self.reader.take()
        self.assertEqual((first.stamp_ns, len(first.rgb), len(first.depth)), (1, 7, 4))
        np.testing.assert_array_equal(first.depth["right_wrist"], [[1, np.nan]])
        self.deliver(1, *missing)
        for role, kind in self.reader.channels - {missing}:
            self.deliver(2, role, kind)
        second = self.reader.take()
        self.assertEqual(second.stamp_ns, 2)
        self.assertTrue((second.rgb["head"] == 2).all())
        self.assertTrue((first.rgb["head"] == 1).all())
        self.assertFalse(self.reader.ready)
        self.assertEqual(self.reader.received[missing], 2)

    def test_incomplete_windows_are_bounded_and_bad_encoding_is_rejected(self):
        for stamp in range(1, 11):
            self.deliver(stamp, "head", "rgb")
        self.assertEqual(min(self.reader.pending), 3)
        self.assertEqual(self.reader.missing["rear", "rgb"], 2)
        self.assertFalse(self.reader.ready)
        with self.assertRaises(ValueError):
            self.deliver(10, "chest", "depth", encoding="16UC1")

    def test_requested_roles_subscribe_only_to_their_rgb_and_depth(self):
        modules = {
            "rclpy.qos": SimpleNamespace(qos_profile_sensor_data=object()),
            "sensor_msgs.msg": SimpleNamespace(Image=object),
        }
        node = Mock()
        with patch.dict(sys.modules, modules):
            self.reader = CameraGroupReader(node, Mock(), self.camera, roles=("head", "right_wrist"))
            for roles in ([], ["head", "head"], ["unknown"], "head"):
                with self.subTest(roles=roles), self.assertRaises(ValueError):
                    CameraGroupReader(node, Mock(), self.camera, roles=roles)
            wrist = CameraGroupReader(Mock(), Mock(), self.camera, roles=("right_wrist",), kinds=("rgb",))
            self.assertEqual(wrist.channels, {("right_wrist", "rgb")})
            for roles, kinds in ((("left",), ("depth",)), (("head",), ("label",)), (("head",), ()),
                                 (("head",), "rgb"), (("head",), ("rgb", "rgb"))):
                with self.subTest(roles=roles, kinds=kinds), self.assertRaises(ValueError):
                    CameraGroupReader(Mock(), Mock(), self.camera, roles=roles, kinds=kinds)
        expected = {(r, k) for r in ("head", "right_wrist") for k in ("rgb", "depth")}
        self.assertEqual(self.reader.channels, expected)
        self.assertEqual({c.args[1] for c in node.create_subscription.call_args_list},
                         {f"/robot/sim/cameras/{r}/{k}" for r, k in expected})
        for r, k in expected - {("right_wrist", "depth")}:
            self.deliver(1, r, k)
        self.deliver(2, "right_wrist", "depth")
        self.assertFalse(self.reader.ready)
        self.deliver(1, "right_wrist", "depth")
        group = self.reader.take()
        self.assertEqual((group.stamp_ns, set(group.rgb), set(group.depth)),
                         (1, {"head", "right_wrist"}, {"head", "right_wrist"}))


if __name__ == "__main__":
    unittest.main()
