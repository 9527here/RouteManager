"""场景来源匹配、路径边界与 Genie→SimScene 变换一致性。"""
import hashlib
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from scripts import simscene_recipes as recipes


class ProvenanceTests(unittest.TestCase):
    def test_scene_id_cannot_escape_local_store(self):
        store = SimpleNamespace(path=Path('/tmp/store'))
        for name in ('../escape', '/absolute', '', '1bad', 'x' * 65):
            with self.assertRaises(ValueError):
                recipes.origin_path(store, name)

    def test_position_edit_keeps_asset_origin_but_replacement_does_not(self):
        with tempfile.TemporaryDirectory() as temporary:
            store = SimpleNamespace(path=Path(temporary))
            asset = store.path / 'asset.usda'
            asset.write_text('original asset')
            origin = {'provider': 'genie_sim', 'objects': {'prop_0': {
                'asset_path': str(asset), 'asset_sha256': hashlib.sha256(asset.read_bytes()).hexdigest(),
                'asset_id': 'known_asset'}}}
            recipes._json(recipes.origin_path(store, 'example'), origin)
            scene = {'scene_id': 'example', 'revision': 2, 'objects': {'prop_0': {
                'asset_path': str(asset), 'position': [2, 3, 4]}}}
            self.assertEqual(recipes.origin_for_scene(store, scene)['objects']['prop_0']['asset_id'], 'known_asset')
            asset.write_text('replaced asset')
            self.assertEqual(recipes.origin_for_scene(store, scene)['objects'], {})


@unittest.skipUnless(importlib.util.find_spec('simscene'), '使用独立 SimScene 控制环境验证 USD 转换')
class ComponentConversionTests(unittest.TestCase):
    def test_components_do_not_apply_original_translation_or_rotation_twice(self):
        import math
        import numpy as np
        from pxr import Usd, UsdGeom, Gf
        from simscene.usd_export import export_scene
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            source = directory / 'source.usda'
            stage = Usd.Stage.CreateNew(str(source))
            UsdGeom.SetStageMetersPerUnit(stage, 1.)
            UsdGeom.SetStageUpAxis(stage, 'Z')
            root = UsdGeom.Xform.Define(stage, '/World')
            stage.SetDefaultPrim(root.GetPrim())
            prop = UsdGeom.Xform.Define(stage, '/World/Objects/prop_0')
            position, q = [1., 2., 0.], [math.cos(.3), 0., 0., math.sin(.3)]
            prop.AddTranslateOp().Set(Gf.Vec3d(*position))
            prop.AddOrientOp().Set(Gf.Quatf(*q))
            prop.AddTranslateOp(opSuffix='floor').Set(Gf.Vec3d(0., 0., .1))
            UsdGeom.Cube.Define(stage, '/World/Objects/prop_0/Geometry').CreateSizeAttr(.2)
            stage.GetRootLayer().Save()
            cache = UsdGeom.BBoxCache(0, ['default', 'render'])
            expected = cache.ComputeWorldBound(prop.GetPrim()).ComputeAlignedRange()
            plan = {'scene_path': str(source), 'scene_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
                    'objects': [{'asset_id': 'known', 'position_m': position, 'orientation_wxyz': q}]}
            components = directory / 'components'
            components.mkdir()
            item = recipes._components(plan, components)[0]
            exported = directory / 'export.usda'
            export_scene({'revision': 1, 'objects': {'prop_0': {
                'kind': 'asset', 'asset_path': item['asset_path'], 'asset_physics': 'visual_only',
                'asset_lights': 'disabled', 'position': position, 'orientation_wxyz': q}}}, exported)
            loaded = Usd.Stage.Open(str(exported))
            actual = UsdGeom.BBoxCache(0, ['default', 'render']).ComputeWorldBound(loaded.GetDefaultPrim()).ComputeAlignedRange()
            np.testing.assert_allclose(actual.GetMin(), expected.GetMin(), atol=1e-6)
            np.testing.assert_allclose(actual.GetMax(), expected.GetMax(), atol=1e-6)


if __name__ == '__main__':
    unittest.main()
