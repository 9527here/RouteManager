"""验证网页运动学使用 USD 关节轴、连杆和米制度量。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from asset_library.articulation import read_rig
from asset_library.collision_preview import export_colliders
from asset_library.collision_guard import compile_pairs, export_guard
from asset_library.gripper_controls import bind_grippers
from asset_library.preview import generate_preview


class ArticulationTest(unittest.TestCase):
    def test_guard_keeps_shape_filters_and_checks_visual_only_links(self):
        import trimesh
        from pxr import Usd, UsdGeom, UsdPhysics

        with TemporaryDirectory() as temporary:
            directory = Path(temporary)
            path = directory / "robot.usda"
            stage = Usd.Stage.CreateNew(str(path))
            groups = [UsdPhysics.CollisionGroup.Define(stage, "/Group" + name) for name in ("A", "B")]
            groups[0].CreateFilteredGroupsRel().SetTargets([groups[1].GetPath()])
            for name in ("A", "B", "Tip"):
                body = UsdGeom.Xform.Define(stage, "/" + name)
                UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
                for k in (1, 2):
                    prim = UsdGeom.Cube.Define(stage, f"/{name}/Box{k}").GetPrim()
                    if name in ("A", "B"):
                        UsdPhysics.CollisionAPI.Apply(prim)
                        if k == 1:
                            groups[int(name == "B")].GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([prim.GetPath()])
            UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath("/A/Box2")).CreateFilteredPairsRel().SetTargets(["/Tip"])
            stage.GetRootLayer().Save()
            generate_preview(path, directory)
            output = directory / "guard.glb"
            self.assertTrue(export_guard(path, directory / "model.glb", output))
            guard = trimesh.load_scene(output).metadata["guard"]
            self.assertEqual(guard["fallbackBodies"], 1)
            pairs = {frozenset(pair) for pair in guard["allowed"]}
            classes = {p: c for p, (_, c) in guard["parts"].items()}
            for a, b, enabled in (("/A/Box1", "/B/Box1", False), ("/A/Box2", "/Tip/Box1", False),
                                  ("/A/Box1", "/B/Box2", True), ("/A/Box1", "/Tip/Box1", True)):
                self.assertEqual(frozenset([classes[a], classes[b]]) in pairs, enabled)
            joint = UsdPhysics.RevoluteJoint.Define(stage, "/ArmJoint")
            joint.CreateBody0Rel().SetTargets(["/A"])
            joint.CreateBody1Rel().SetTargets(["/B"])
            parts = [dict(body=p, path=p+"/Box2", origin=p+"/Box2") for p in ("/A", "/B")]
            self.assertEqual(compile_pairs(stage, parts), [])

    def test_one_control_per_hand_uses_only_applied_mimics(self):
        from pxr import Sdf, Usd

        stage = Usd.Stage.CreateInMemory()
        joints = []
        for side in ("left", "right"):
            names = [side + "_gripper_" + suffix for suffix in
                     ("joint", "left_in_joint", "left_3_joint", "left_main_joint")]
            for index, name in enumerate(names):
                path = "/" + name
                prim = stage.DefinePrim(path, "PhysicsRevoluteJoint")
                if index:
                    prim.CreateRelationship("physxMimicJoint:rotZ:referenceJoint").SetTargets(["/" + names[index-1]])
                    prim.CreateAttribute("physxMimicJoint:rotZ:gearing", Sdf.ValueTypeNames.Float).Set(-1 if index == 1 else 1)
                if index in (1, 2):
                    prim.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit(["PhysxMimicJointAPI:rotZ"]))
                joints.append(dict(name=name, path=path, movable=True, closed_loop=False))
        bind_grippers(stage, joints, [])
        self.assertEqual([j["gripper_control"] for j in joints], [0, 0, 0, 0, 4, 4, 4, 4])
        for start in (0, 4):
            self.assertEqual(joints[start+1]["gripper_ratio"], 1)
            self.assertEqual(joints[start+2]["gripper_ratio"], -1)
            self.assertNotIn("gripper_ratio", joints[start+3])

    def test_prismatic_and_revolute_use_owning_rigid_body_and_native_limits(self):
        from pxr import Sdf, Usd, UsdGeom, UsdPhysics

        with TemporaryDirectory() as temporary:
            folder = Path(temporary)
            path = folder / "robot.usda"
            stage = Usd.Stage.CreateNew(str(path))
            base = UsdGeom.Xform.Define(stage, "/Robot")
            stage.SetDefaultPrim(base.GetPrim())
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage, 0.01)

            for name, position in (("Base", (0, 0, 0)), ("Slide", (0, 0, 30)), ("Tip", (20, 0, 30))):
                xform = UsdGeom.Xform.Define(stage, "/Robot/" + name)
                xform.AddTranslateOp().Set(position)
                UsdPhysics.RigidBodyAPI.Apply(xform.GetPrim())
                UsdGeom.Cube.Define(stage, str(xform.GetPath()) + "/Shell")

            slide = UsdPhysics.PrismaticJoint.Define(stage, "/Robot/Lift")
            slide.GetBody0Rel().SetTargets([Sdf.Path("/Robot/Base")])
            slide.GetBody1Rel().SetTargets([Sdf.Path("/Robot/Slide")])
            slide.CreateAxisAttr("Z")
            slide.CreateLowerLimitAttr(0)
            slide.CreateUpperLimitAttr(60)

            arm = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/Wrist")
            arm.GetBody0Rel().SetTargets([Sdf.Path("/Robot/Slide")])
            arm.GetBody1Rel().SetTargets([Sdf.Path("/Robot/Tip")])
            arm.CreateAxisAttr("Y")
            arm.CreateLocalPos0Attr((20, 0, 0))
            arm.CreateLowerLimitAttr(-30)
            arm.CreateUpperLimitAttr(45)
            stage.GetRootLayer().Save()
            generate_preview(path, folder)
            rig = read_rig(path, folder / "model.glb")
            joints = {joint["name"]: joint for joint in rig["joints"]}

            self.assertEqual(len(rig["meshes"]["/Robot/Tip"]), 1)
            self.assertEqual([edge["child"] for edge in rig["edges"]], ["/Robot/Slide", "/Robot/Tip"])
            self.assertTrue(all(j["movable"] for j in joints.values()))
            np.testing.assert_allclose(joints["Lift"]["axis"], [0, 1, 0])
            np.testing.assert_allclose([joints["Lift"][key] for key in ("rest", "lower", "upper")], [.3, 0, .6])
            np.testing.assert_allclose(joints["Wrist"]["pivot"], [.2, .3, 0])
            np.testing.assert_allclose(joints["Wrist"]["axis"], [0, 0, -1])
            self.assertEqual((joints["Wrist"]["lower"], joints["Wrist"]["upper"]), (-30, 45))

    def test_hidden_collider_inherits_owner_and_respects_units_and_disabled_shapes(self):
        import trimesh
        from pxr import Usd, UsdGeom, UsdPhysics

        with TemporaryDirectory() as temporary:
            folder = Path(temporary)
            path = folder / "collision.usda"
            stage = Usd.Stage.CreateNew(str(path))
            UsdGeom.SetStageUpAxis(stage, "Z")
            UsdGeom.SetStageMetersPerUnit(stage, .01)
            body = UsdGeom.Xform.Define(stage, "/Robot")
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            root = UsdGeom.Xform.Define(stage, "/Robot/Collisions")
            UsdPhysics.CollisionAPI.Apply(root.GetPrim())
            root.MakeInvisible()
            root.AddTranslateOp().Set((20, 0, 30))
            cube = UsdGeom.Cube.Define(stage, "/Robot/Collisions/Block")
            cube.CreateSizeAttr(10)
            ignored = UsdGeom.Cube.Define(stage, "/Robot/Collisions/Disabled")
            ignored.CreateSizeAttr(500)
            UsdPhysics.CollisionAPI.Apply(ignored.GetPrim()).CreateCollisionEnabledAttr(False)
            stage.GetRootLayer().Save()
            output = folder / "colliders.glb"
            self.assertTrue(export_colliders(path, output))
            scene = trimesh.load_scene(output)
            self.assertIn("/Robot", scene.graph.nodes_geometry)
            np.testing.assert_allclose(scene.bounds, [[.15, .25, -.05], [.25, .35, .05]], atol=1e-6)
