"""目录与 HTTP 文件边界；不启动 Isaac Sim 或修改源资产。"""
import json
import tempfile
import unittest
from pathlib import Path

from asset_library.catalog import Catalog, local_asset_id, version_key
from asset_library.server import PreviewJobs
from asset_library.simready_index import ONLINE_SOURCE, REPO_URL, build_index, records


class AssetCatalogTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.catalog = Catalog(self.root)

    def tearDown(self):
        self.directory.cleanup()

    def add(self, filename, **kwargs):
        path = self.root / filename
        path.write_text("test")
        self.catalog.add(path, **kwargs)
        return path

    def test_alias_search_and_combined_filters(self):
        self.add("box.usda", name="收纳箱", source="甲", category="容器与包装")
        self.add("paper.glb", name="纸盒", source="乙", layer="L3", category="容器与包装", description="carton")
        self.add("robot.usd", name="双臂机器人", source="甲", category="机器人")
        result = self.catalog.search(query="纸箱", source="乙", format="GLB", layer="L3")
        self.assertEqual(result["total"], 1)
        self.assertEqual(result["assets"][0]["name"], "纸盒")
        self.assertEqual(self.catalog.search(query="不存在型号")["total"], 0)

    def test_deduplicate_same_real_asset(self):
        path = self.add("robot.usd", name="原件")
        (self.root / "alias.usd").symlink_to(path)
        self.catalog.add(self.root / "alias.usd", name="重复入口")
        self.assertEqual(len(self.catalog.assets), 1)

    def test_d3_releases_share_one_card_and_old_links_resolve_to_current(self):
        folders = ("GGD_D3_1130", "GGD_D3_1201", "D3测试柜_模型包", "GGD_D3_Item044",
                   "GGD_D3_1201_无Overview", "GGD_D3_IsaacSim62", "独立校准工位")
        files = {}
        for folder in folders:
            path = self.root / folder / "GGD_D3.usda"
            path.parent.mkdir()
            path.write_text(folder)
            files[folder] = path
        current = files["GGD_D3_1201"]
        self.catalog.add_d3_packages(current.parent)
        self.assertEqual({a["path"] for a in self.catalog.assets.values()}, {str(current), str(files["独立校准工位"])})
        old = local_asset_id(files["GGD_D3_1130"])
        self.assertEqual(self.catalog.get(old)["path"], str(current))
        matches = self.catalog.search(query="GGD_D3_1130", selected_id=old)
        self.assertEqual(matches["selected_asset"]["id"], local_asset_id(current))
        self.assertEqual(matches["total"], 1)
        pinned = Catalog(self.root)
        pinned.add_d3_packages(files["GGD_D3_1130"].parent)
        self.assertEqual(pinned.get(local_asset_id(current))["path"], str(files["GGD_D3_1130"]))

    def test_category_counts_follow_query_and_other_filters_before_pagination(self):
        self.add("robot1.usda", name="测试甲", source="本厂", category="机器人")
        self.add("robot2.usda", name="测试乙", source="本厂", category="机器人")
        self.add("button.usda", name="测试按钮", source="本厂", category="按钮与开关")
        self.add("imported.usda", name="测试设备", source="外部", category="机器人")
        self.add("scene.usda", name="厂房", source="本厂", category="工厂与场景")
        result = self.catalog.search(query="测试", source="本厂", category="机器人", offset=1, limit=1)
        self.assertEqual(result["category_counts"], {"机器人": 2, "按钮与开关": 1})
        self.assertEqual((result["total"], len(result["assets"])), (2, 1))

    def test_pagination_and_internal_fields(self):
        for i in range(8):
            self.add(f"asset{i}.usd", name=f"资产 {i}")
        result = self.catalog.search(offset=3, limit=2)
        self.assertEqual(result["total"], 8)
        self.assertEqual([a["name"] for a in result["assets"]], ["资产 3", "资产 4"])
        self.assertNotIn("preview_source", result["assets"][0])

    def test_selection_is_scoped_to_all_matching_results_across_pages(self):
        for i in range(4):
            self.add(f"robot{i}.usd", name=f"机器人 {i}", category="机器人")
        self.add("person.usd", name="人物", category="人物与角色")
        last = self.catalog.search(query="机器人")["assets"][-1]
        # 获取到上游在线项后，原在线编号也应能打开同一条本地资产。
        self.catalog.aliases["old-online-id"] = last["id"]
        page = self.catalog.search(category="机器人", limit=1, selected_id="old-online-id")
        self.assertNotEqual(page["assets"][0]["id"], last["id"])
        self.assertEqual(page["selected_asset"]["id"], last["id"])
        for filters in ({"query": "人物"}, {"category": "人物与角色"}, {"query": "不存在型号"}):
            self.assertIsNone(self.catalog.search(**filters, selected_id=last["id"])["selected_asset"])

    def test_file_change_invalidates_identifier(self):
        path = self.add("robot.usd")
        before = version_key(path)
        path.write_text("different content")
        self.assertNotEqual(before, version_key(path))

    def test_old_lighting_is_invalidated_without_rebuilding_geometry(self):
        from unittest.mock import patch
        from PIL import Image
        from asset_library.thumbnail_cache import current_thumbnail, write_thumbnail

        self.add("cabinet.usda", name="控制柜")
        row = next(iter(self.catalog.assets.values()))
        with patch("asset_library.server.STATE", self.root), patch("asset_library.catalog.STATE", self.root):
            directory = PreviewJobs.directory(row)
            directory.mkdir(parents=True)
            thumbnail = directory / "thumbnail.png"
            image = Image.new("RGB", (16, 16), "#b6bdc1")
            image.save(thumbnail)
            (directory / "model.glb").write_bytes(b"cached GLB")
            (directory / "metadata.json").write_text('{"triangle_count":12}')
            jobs = PreviewJobs()
            try:
                self.assertIsNone(jobs.cached(row, thumbnail_only=True))
                self.assertFalse(self.catalog.public(row).get("thumbnail_url"))
                self.assertEqual(jobs.cached(row, thumbnail_only=False)["state"], "ready")
                write_thumbnail(image, thumbnail)
                self.assertTrue(current_thumbnail(thumbnail))
                self.assertEqual(jobs.cached(row, thumbnail_only=True)["thumbnail_url"],
                                 self.catalog.public(row)["thumbnail_url"])
            finally:
                jobs.pool.shutdown()

    def test_simready_intake_requires_registration_and_keeps_provenance(self):
        folder = self.root / "workbench" / "pinned-version"
        folder.mkdir(parents=True)
        entry = folder / "workbench.usda"
        entry.write_text("#usda 1.0")
        self.catalog.add_simready_intake(self.root)
        self.assertEqual(self.catalog.assets, {})

        marker = folder / "asset-library.json"
        source = "https://huggingface.co/datasets/nvidia/simready-assets/blob/revision/workbench"
        marker.write_text(json.dumps({
            "entry": entry.name, "asset": "workbench", "name": "工业工作台", "category": "家具与设施",
            "source_url": source, "license": "CC-BY-4.0", "publisher": "NVIDIA",
            "revision": "a" * 40, "license_url": "https://creativecommons.org/licenses/by/4.0/",
            "preview": {"dimensions_m": [1.2, 0.8, 0.9]},
        }))
        self.catalog.add_simready_intake(self.root)
        row = self.catalog.search(query="工业工作台")["assets"][0]
        self.assertEqual((row["path"], row["source_url"], row["license"]), (str(entry), source, "CC-BY-4.0"))

    def test_simready_requires_matching_thumbnail_and_links_local_entry(self):
        slug = "fixture_switch_a01"
        source = next(row for row in records() if row["slug"] == slug)
        url = f"{REPO_URL}/blob/{source['revision']}/{slug}/simready_usd/{source['filename']}"
        assets = {url: {"id": "abc123", "still": {"files": {"tile": "still_tile.jpg"}}}}
        self.assertEqual(len(build_index(source["package_url"], {"assets": assets})), 1)
        with self.assertRaisesRegex(ValueError, "没有匹配"):
            build_index(source["package_url"], {"assets": {url.replace(source["revision"], "b" * 40): assets[url]}})

        self.add("switch.usda", name="已下载开关", source_asset=slug)
        self.catalog.add_simready_online()
        self.assertEqual(self.catalog.get(source["id"])["name"], "已下载开关")
        self.assertEqual(self.catalog.search(source=ONLINE_SOURCE, availability="local")["total"], 0)

    def test_local_simready_copies_follow_official_identity_and_revision(self):
        source = next(row for row in records() if row["slug"] == "fixture_switch_a01")
        old = self.add("old.usd", name="已缓存开关", source_asset=source["slug"], source_revision="older")
        current = self.add("pinned.usd", name="已下载开关", source_asset=source["slug"], source_revision=source["revision"])
        other = self.add("other.usd", name="已下载开关", source_asset="different_variant")
        self.catalog.add_simready_online()
        self.assertEqual(self.catalog.get(source["id"])["path"], str(current))
        self.assertEqual(self.catalog.get(local_asset_id(old))["path"], str(current))
        self.assertEqual(self.catalog.get(local_asset_id(other))["path"], str(other))
        self.assertEqual(self.catalog.search(availability="local")["total"], 2)


if __name__ == "__main__":
    unittest.main()
