"""防止默认入口再次指向扫描裁剪试作。"""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from power_eval.factory_scans import viewer_control, web


class FactoryLayoutSourcesTest(unittest.TestCase):
    def test_editable_and_reference_resolve_to_independent_directories(self):
        with tempfile.TemporaryDirectory() as temp:
            base = Path(temp)
            models, originals = base / "models", base / "scans"
            for directory in (models, originals):
                (directory / "kemira").mkdir(parents=True)
            for directory, name in (
                (models, "world.usda"),
                (originals, "world.usda"),
                (originals, "reference.usda"),
            ):
                (directory / "kemira" / name).touch()
            with (
                patch.object(viewer_control, "LAYOUTS", models),
                patch.object(viewer_control, "OUTPUT", originals),
            ):
                self.assertEqual(
                    viewer_control.check("kemira", "editable", "overview"),
                    models / "kemira/world.usda",
                )
                self.assertEqual(
                    viewer_control.check("kemira", "reference", "aisle"),
                    originals / "kemira/reference.usda",
                )
                with self.assertRaises(ValueError):
                    viewer_control.check("kemira", "reference", "cabinets")

    def test_original_photos_require_a_real_local_capture(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            for name in ("pallet_warehouse", "kemira"):
                for sub in ("models", "scans"):
                    folder = root / sub / name / "photographs"
                    folder.mkdir(parents=True)
                    (folder / "overview.jpg").touch()
            with (
                patch.object(web, "LAYOUTS", root / "models"),
                patch.object(web, "OUTPUT", root / "scans"),
            ):
                path, _ = web.asset("/factory/scans/kemira/photographs/overview.jpg")
                self.assertEqual(path, root / "scans/kemira/photographs/overview.jpg")
                with self.assertRaises(ValueError):
                    web.asset("/factory/scans/pallet_warehouse/photographs/overview.jpg")
            with self.assertRaises(ValueError):
                viewer_control.check("pallet_warehouse", "reference", "overview")
