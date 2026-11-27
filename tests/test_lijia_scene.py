import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

from power_eval.factory.grid import write_map
from power_eval.unified.contract import layout


class LijiaEvaluationTest(unittest.TestCase):
    def test_two_declared_device_types_keep_their_coordinate_frames(self):
        cabinet = {
            "id": "cab_01",
            "type": "original_power_cabinet",
            "pose": {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]},
        }
        d3 = {
            "id": "d3_01",
            "type": "GGD_D3",
            "pose": {"position": [0.05, 1.55, 0], "orientation": [0, 0, 0, 1]},
        }
        result = layout({"frame_id": "map", "scene_version": "test", "devices": [cabinet, d3]})
        self.assertEqual(result["devices"][1], d3)
        with self.assertRaises(ValueError):
            layout(
                {
                    "frame_id": "map",
                    "scene_version": "test",
                    "devices": [cabinet, {**d3, "type": "unknown"}],
                }
            )

    def test_survey_map_keeps_unknown_cells_and_adds_the_new_device(self):
        try:
            from pxr import Usd, UsdGeom, UsdPhysics
        except ImportError:
            self.skipTest("当前解释器没有 OpenUSD")
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp)
            stage = Usd.Stage.CreateInMemory()
            world = UsdGeom.Xform.Define(stage, "/World")
            stage.SetDefaultPrim(world.GetPrim())
            for path, size, center in (("Survey", 15, (1, 1, 1)), ("D3", 0.16, (0.75, 0.65, 0.45))):
                box = UsdGeom.Cube.Define(stage, "/World/" + path)
                box.CreateSizeAttr(size)
                box.AddTranslateOp().Set(center)
                UsdPhysics.CollisionAPI.Apply(box.GetPrim())
            raw = np.full((40, 40), 254, np.uint8)
            raw[0:3] = 205
            raw[12, 14] = 0
            Image.fromarray(raw).save(f / "survey.pgm")
            (f / "scene.json").write_text(json.dumps({}))
            grid = write_map(
                stage,
                f,
                [0, 0, 2, 2],
                "/World/Robot",
                "/World/Floor",
                (0.015, 2.2),
                survey_image=f / "survey.pgm",
                baked_roots=["/World/Survey"],
            )
            pix = np.asarray(Image.open(f / "map.pgm"))
            self.assertTrue(np.array_equal(pix[0:3], raw[0:3]))
            self.assertEqual(pix[12, 14], 0)
            self.assertTrue(grid.occupied[grid.cell((0.75, 0.65))])
            self.assertFalse(grid.occupied[grid.cell((1.2, 1.1))])


if __name__ == "__main__":
    unittest.main()
