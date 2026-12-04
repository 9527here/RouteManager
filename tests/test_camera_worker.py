import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from power_eval.unified.camera_worker import CameraWorker, _RenderPublisher

try:
    from pxr import Gf, Sdf, Usd, UsdGeom
except ModuleNotFoundError:
    Usd = None


@unittest.skipIf(Usd is None, "需要 OpenUSD Python 绑定")
class TestCameraWorker(unittest.TestCase):
    def test_world_transforms_and_material_switches_are_session_only(self):
        worker = CameraWorker.__new__(CameraWorker)
        worker.gf, worker.sdf, worker.usd_geom = Gf, Sdf, UsdGeom
        worker.transform_ops, worker.transform_values = {}, {}
        worker.attributes, worker.attribute_values = {}, {}
        worker.relationships, worker.relationship_targets = {}, {}
        worker.transform_paths = worker.attribute_paths = worker.relationship_paths = None
        worker.camera_indices = {"head": 0}
        worker.camera_poses = np.zeros((1, 1, 7), dtype=np.float64)
        worker.stage = Usd.Stage.CreateInMemory()
        stage = worker.stage
        root = UsdGeom.Xform.Define(stage, "/World")
        root.AddTranslateOp().Set(Gf.Vec3d(10.0, 0.0, 0.0))
        body = UsdGeom.Xform.Define(stage, "/World/Body")
        shape = UsdGeom.Cube.Define(stage, "/World/Body/Lens").GetPrim()
        attr = shape.CreateAttribute("inputs:emissiveColor", Sdf.ValueTypeNames.Color3f)
        attr.Set(Gf.Vec3f(0.0))
        rel = shape.CreateRelationship("material:binding")
        rel.SetTargets([Sdf.Path("/World/Unlit")])
        root_before = stage.GetRootLayer().ExportToString()
        stage.SetEditTarget(stage.GetSessionLayer())
        position = np.eye(4)
        position[3, :3] = (2.0, 3.0, 4.0)
        snapshot = {
            "stamp_ns": 1_234,
            "camera_poses": {"head": [2.0, 3.0, 4.0, 0.0, 0.0, 0.0, 1.0]},
            "transforms": [(str(body.GetPath()), position.ravel().tolist())],
            "attributes": [(str(attr.GetPath()), (0.0, 1.0, 0.0))],
            "relationships": [(str(rel.GetPath()), ["/World/Lit"])],
        }
        worker._apply_snapshot(snapshot, ("head",))
        world_body = UsdGeom.XformCache().GetLocalToWorldTransform(body.GetPrim())
        self.assertEqual(tuple(world_body.ExtractTranslation()), (2.0, 3.0, 4.0))
        self.assertTrue(body.GetResetXformStack())
        self.assertEqual(attr.Get(), Gf.Vec3f(0.0, 1.0, 0.0))
        self.assertEqual(rel.GetTargets(), [Sdf.Path("/World/Lit")])
        self.assertEqual(stage.GetRootLayer().ExportToString(), root_before)
        with self.assertRaisesRegex(ValueError, "完整场景快照"):
            worker._apply_snapshot({**snapshot, "relationships": []}, ("head",))


class TestCameraWorkerRender(unittest.TestCase):
    def test_new_episode_rewarms_even_without_reset_flag(self):
        worker = CameraWorker.__new__(CameraWorker)
        worker.stamp_ns = 0
        worker.episode_id = None
        worker.timeline = Mock(get_current_time=Mock(return_value=0.0), is_playing=Mock(return_value=False))
        worker._apply_snapshot = Mock()
        worker._time = Mock(return_value=SimpleNamespace(sec=0, nanosec=0))
        publisher = _RenderPublisher()
        pixels = np.zeros((6, 8, 3), dtype=np.uint8)
        frames = [(SimpleNamespace(frame_id="head_optical"), [(publisher, pixels, "rgb8")], None, None)]

        def capture(_stamp, *, warm, submit):
            if not warm:
                submit(None, frames, None)
            return not warm

        worker.sensors = SimpleNamespace(
            cameras={"head": (None, {"rgb": (None, publisher)}, None, None)},
            render_steps=0, last_render_wait_s=0.0, rendered_by_role={"head": 0}, last_capture_issue=None,
            images=Mock(side_effect=capture),
        )
        observation = {"channels": {"head": {"rgb"}}, "episode_id": "first"}
        result = worker.render(observation)
        self.assertEqual(result["status"], "frame")
        self.assertEqual(result["episode_id"], "first")
        self.assertIs(result["images"]["head"]["rgb"], pixels)
        self.assertTrue(publisher.subscribed)
        successor = worker.render({**observation, "episode_id": "second"})
        self.assertEqual(successor["status"], "unready")
        self.assertEqual(successor["images"], {})
        self.assertTrue(worker.sensors.images.call_args.kwargs["warm"])
