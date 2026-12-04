"""覆盖 USD 单位和官方修订匹配，避免网页展示错误的物理数据。"""
import tempfile
import unittest
from pathlib import Path

from asset_library.asset_details import parse_indexed_details
from asset_library.usd_details import inspect_usd


class AssetDetailsTests(unittest.TestCase):
    def test_centimeter_stage_converts_linear_limits_and_explicit_mass(self):
        from pxr import Usd, UsdGeom, UsdPhysics

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "model.usda"
            stage = Usd.Stage.CreateNew(str(path))
            root = UsdGeom.Xform.Define(stage, "/Device").GetPrim()
            stage.SetDefaultPrim(root)
            UsdGeom.SetStageMetersPerUnit(stage, 0.01)
            UsdPhysics.SetStageKilogramsPerUnit(stage, 0.5)
            part = UsdGeom.Cube.Define(stage, "/Device/Part").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(part)
            UsdPhysics.CollisionAPI.Apply(part).CreateCollisionEnabledAttr(False)
            UsdPhysics.MassAPI.Apply(part).CreateMassAttr(4.0)
            j = UsdPhysics.PrismaticJoint.Define(stage, "/Device/Travel")
            j.CreateAxisAttr("X")
            j.CreateUpperLimitAttr(2.5)
            j.CreateBody1Rel().SetTargets(["/Device/Part"])
            drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
            drive.CreateStiffnessAttr(250.0)
            stage.GetRootLayer().Save()

            data = inspect_usd(path)
            self.assertEqual(data["explicit_rigid_mass_kg"], 2.0)
            self.assertEqual(data["counts"]["active_colliders"], 0)
            self.assertEqual(data["counts"]["colliders"], 1)
            self.assertAlmostEqual(data["joints"][0]["upper"], 0.025)
            self.assertEqual(data["joints"][0]["limit_unit"], "m")
            self.assertEqual(data["joints"][0]["bodies"], [[], ["/Device/Part"]])
            self.assertEqual(data["joints"][0]["drives"][0]["stiffness"], 250.0)

    def test_official_specs_must_match_entire_source_path(self):
        prefix = "https://huggingface.co/datasets/nvidia/simready-assets/blob/"
        expected = prefix + "d" * 40 + "/foo/simready_usd/example.usd"
        other_version = expected.replace("d" * 40, "e" * 40)
        wrong = {"source": {"path": other_version, "usd_properties": [
            {"name": "simready_metadata_mass", "value_numeric": 500},
        ]}}
        correct = {"source": {"path": expected.replace("https://", "hf://").replace("/blob/", "/resolve/"),
                             "usd_properties": [{"name": "simready_metadata_mass", "value_numeric": 0.3}]}}
        self.assertEqual(parse_indexed_details({"hits": [wrong]}, expected), {"origin": "online_missing"})
        self.assertEqual(parse_indexed_details({"hits": [wrong, correct]}, expected)["simready"]["mass_kg"], 0.3)
