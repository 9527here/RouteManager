from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

import numpy as np
from builtin_interfaces.msg import Time
from scipy.spatial.transform import Rotation

from power_eval.unified.frames import Frames, matrix


class FramesTest(TestCase):
    def setUp(self):
        rng = np.random.default_rng(42)
        self.poses = np.column_stack((
            rng.uniform(-16, 16, size=(5, 3)),
            Rotation.random(5, random_state=rng).as_quat(),
        )).astype(np.float32)
        self.frames = Frames.__new__(Frames)
        self.frames.robot_local_tf = False
        self.frames.w = SimpleNamespace(arm=Mock())
        self.frames.w.arm.get_link_transforms.return_value = self.poses[None]
        self.frames.fixed = {"head_optical": ("head", np.eye(4))}
        self.frames.base_index = 0
        self.frames.dynamic_edges = (("head", "base_link"), ("elbow", "shoulder"), ("wrist", "elbow"))
        self.frames.parent_indices = np.array([0, 2, 3])
        self.frames.child_indices = np.array([1, 3, 4])
        self.bridge = Mock()
        self.stamp = Time(sec=3, nanosec=123)

    @staticmethod
    def unpack(message):
        p = message.transform.translation
        q = message.transform.rotation
        return matrix([p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def test_batched_poses_match_original_rigid_transforms(self):
        self.frames.publish(self.bridge, self.stamp, static=True)
        messages = self.bridge.tf.publish.call_args.args[0].transforms
        frames = [matrix(p) for p in self.poses]
        base = frames[0]
        ground = np.eye(4)
        ground[:2, 3] = base[:2, 3]
        ground[:3, :3] = Rotation.from_euler("z", np.arctan2(base[1, 0], base[0, 0])).as_matrix()
        expected = [base, *(np.linalg.solve(frames[p], frames[c]) for p, c in zip(
            self.frames.parent_indices, self.frames.child_indices, strict=True
        )), np.linalg.solve(base, ground)]
        keys = [("base_link", "map"), *self.frames.dynamic_edges, ("ground_reference", "base_link")]
        for actual, reference, key in zip(messages, expected, keys, strict=True):
            self.assertEqual((actual.child_frame_id, actual.header.frame_id), key)
            self.assertEqual(actual.header.stamp, self.stamp)
            np.testing.assert_allclose(self.unpack(actual), reference, atol=1e-10)
        self.bridge.static.publish.assert_called_once()

    def test_robot_local_tf_removes_only_the_world_pose(self):
        self.frames.publish(self.bridge, self.stamp, static=True)
        original = self.bridge.tf.publish.call_args.args[0].transforms
        original_static = self.bridge.static.publish.call_args.args[0].transforms
        self.frames.robot_local_tf = True
        self.frames.publish(self.bridge, self.stamp, static=True)
        self.assertEqual(self.bridge.tf.publish.call_args.args[0].transforms, original[1:])
        self.assertEqual(self.bridge.static.publish.call_args.args[0].transforms, original_static)

    def test_demand_keeps_static_tf_and_resumes_dynamic_tf(self):
        self.bridge.tf.get_subscription_count.return_value = 0
        self.frames.publish(self.bridge, self.stamp, static=True, only_subscribed=True)
        self.bridge.static.publish.assert_called_once()
        self.bridge.tf.publish.assert_not_called()
        self.frames.w.arm.get_link_transforms.assert_not_called()
        self.bridge.tf.get_subscription_count.return_value = 1
        self.frames.publish(self.bridge, self.stamp, only_subscribed=True)
        self.bridge.tf.publish.assert_called_once()
