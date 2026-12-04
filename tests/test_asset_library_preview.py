"""离线预览的真实变换、单位、可见性与输出校验。"""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import trimesh
from PIL import Image
from pxr import Usd, UsdGeom, UsdPhysics

from asset_library.preview import generate_preview
from asset_library.catalog import Catalog
from asset_library.server import PreviewJobs


class AssetPreviewTest(unittest.TestCase):
    def test_listing_and_thumbnail_job_never_build_glb_and_3d_reuses_png(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            source = root / "toy.usda"
            stage = Usd.Stage.CreateNew(str(source))
            UsdGeom.Cube.Define(stage, "/Toy")
            stage.GetRootLayer().Save()
            catalog = Catalog(root)
            row = catalog.add(source, name="测试积木", category="工具与用品")
            with patch("asset_library.catalog.STATE", root / "cache"), patch("asset_library.server.STATE", root / "cache"):
                jobs = PreviewJobs()
                try:
                    self.assertFalse(catalog.search()["assets"][0].get("thumbnail_url"))
                    jobs.status(row, thumbnail_only=True)
                    thumb = jobs.jobs[row["id"], row["version"], True].result(timeout=15)
                    self.assertEqual(thumb["state"], "ready", thumb)
                    out = jobs.directory(row)
                    self.assertEqual({file.name for file in out.iterdir()}, {"thumbnail.png"})
                    stamp = (out / "thumbnail.png").stat().st_mtime_ns
                    self.assertEqual(catalog.search()["assets"][0]["thumbnail_url"], thumb["thumbnail_url"])
                    self.assertEqual(jobs.status(row, start=False), {"state": "missing"})
                    jobs.status(row)
                    model = jobs.jobs[row["id"], row["version"], False].result(timeout=15)
                    self.assertEqual(model["state"], "ready", model)
                    self.assertTrue((out / "model.glb").is_file())
                    self.assertEqual((out / "thumbnail.png").stat().st_mtime_ns, stamp)
                    self.assertEqual(model["thumbnail_url"], thumb["thumbnail_url"])
                finally:
                    jobs.pool.shutdown()

    def test_usd_units_world_transform_visibility_and_axis(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            stage = Usd.Stage.CreateNew(str(root / "asset.usda"))
            UsdGeom.SetStageMetersPerUnit(stage, 0.01)
            UsdGeom.SetStageUpAxis(stage, "Z")
            parent = UsdGeom.Xform.Define(stage, "/World")
            parent.AddTranslateOp().Set((100, 200, 300))
            cube = UsdGeom.Cube.Define(stage, "/World/Visible")
            cube.GetSizeAttr().Set(100)
            cube.AddScaleOp().Set((1, 2, 3))
            cube.GetDisplayColorAttr().Set([(0.9, 0.1, 0.05)])
            hidden = UsdGeom.Cube.Define(stage, "/World/Hidden")
            hidden.GetSizeAttr().Set(100000)
            hidden.MakeInvisible()
            UsdPhysics.RevoluteJoint.Define(stage, "/World/Joint")
            stage.GetRootLayer().Save()
            metadata = generate_preview(root / "asset.usda", root / "out")
            np.testing.assert_allclose(metadata["dimensions_m"], [1, 2, 3])
            np.testing.assert_allclose(metadata["source_bounds_m"], [[0.5, 1, 1.5], [1.5, 3, 4.5]])
            self.assertEqual(metadata["geometry_count"], 1)
            self.assertEqual(metadata["joint_count"], 1)
            scene = trimesh.load_scene(root / "out/model.glb")
            np.testing.assert_allclose(scene.bounds, [[0.5, 1.5, -3], [1.5, 4.5, -1]], atol=1e-6)
            image = np.asarray(Image.open(root / "out/thumbnail.png"))
            self.assertGreater(np.count_nonzero(np.any(image != image[0, 0], axis=2)), 1000)
            self.assertEqual(json.loads((root / "out/metadata.json").read_text())["triangle_count"], 12)

    def test_empty_usd_is_rejected_instead_of_placeholder(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            stage = Usd.Stage.CreateNew(str(root / "empty.usda"))
            UsdGeom.Xform.Define(stage, "/World")
            stage.GetRootLayer().Save()
            with self.assertRaisesRegex(ValueError, "没有可显示"):
                generate_preview(root / "empty.usda", root / "out")
            self.assertFalse((root / "out/metadata.json").exists())

    def test_glb_scene_transforms_are_preserved(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            scene = trimesh.Scene()
            matrix = np.eye(4); matrix[:3, 3] = [4, 5, 6]
            scene.add_geometry(trimesh.creation.box(extents=[1, 2, 3]), transform=matrix)
            (root / "asset.glb").write_bytes(scene.export(file_type="glb"))
            metadata = generate_preview(root / "asset.glb", root / "out")
            np.testing.assert_allclose(metadata["dimensions_m"], [1, 2, 3])
            np.testing.assert_allclose(trimesh.load_scene(root / "out/model.glb").bounds, scene.bounds)

    def test_explicit_root_excludes_context_and_keeps_instance_transforms(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            stage = Usd.Stage.CreateNew(str(root / "instanced.usda"))
            UsdGeom.Xform.Define(stage, "/World")
            floor = UsdGeom.Cube.Define(stage, "/World/Floor")
            floor.GetSizeAttr().Set(100)
            robot = UsdGeom.Xform.Define(stage, "/World/Robot")
            UsdGeom.Xform.Define(stage, "/World/Robot/Prototype")
            cube = UsdGeom.Cube.Define(stage, "/World/Robot/Prototype/Shape")
            cube.GetSizeAttr().Set(2)
            instance = UsdGeom.Xform.Define(stage, "/World/Robot/Copy")
            instance.GetPrim().GetReferences().AddInternalReference("/World/Robot/Prototype")
            instance.GetPrim().SetInstanceable(True)
            instance.AddTranslateOp().Set((5, 0, 0))
            stage.GetRootLayer().Save()
            result = generate_preview(root / "instanced.usda", root / "out", root_prim="/World/Robot")
            self.assertEqual(result["preview_root_prim"], "/World/Robot")
            self.assertEqual(result["geometry_count"], 2)
            # 测试文件默认单位为厘米，两只2单位Cube相距5单位。
            np.testing.assert_allclose(result["dimensions_m"], [0.07, 0.02, 0.02])


if __name__ == "__main__":
    unittest.main()
