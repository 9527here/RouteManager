"""真实本机 HTTP 回归：组合筛选、文件范围、源文件边界与写入校验。"""
import json
import ipaddress
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest.mock import patch

from asset_library.catalog import Catalog
from asset_library.server import AssetServer, extra_lan_networks


class AssetHTTPTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.state_patch = patch("asset_library.server.STATE", self.root / "cache")
        self.state_patch.start()
        catalog = Catalog(self.root)
        for filename, name, category in [("button.usda", "急停按钮", "按钮与开关"), ("robot.usd", "双臂机器人", "机器人")]:
            path = self.root / filename
            path.write_text("fixture")
            catalog.add(path, name=name, category=category)
        catalog.refresh = catalog.summary
        self.server = AssetServer(("127.0.0.1", 0), catalog)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.row = next(iter(catalog.assets.values()))

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.server.previews.pool.shutdown()
        self.state_patch.stop()
        self.temp.cleanup()

    def request(self, path, data=None, headers=None, url=None):
        headers = dict(headers or {})
        if data is not None:
            headers["Content-Type"] = "application/json"
        request = urllib.request.Request((url or self.url) + path, data=json.dumps(data).encode() if data is not None else None, headers=headers)
        try:
            with urllib.request.urlopen(request, timeout=5) as response:
                return response.status, response.read()
        except urllib.error.HTTPError as error:
            return error.code, error.read()

    def test_real_http_search_and_combined_filter(self):
        status, body = self.request("/api/assets?query=" + urllib.parse.quote("急停") + "&format=USDA")
        rows = json.loads(body)
        self.assertEqual(status, 200)
        self.assertEqual(rows["total"], 1)
        self.assertEqual(rows["assets"][0]["name"], "急停按钮")

    def test_cross_origin_and_stale_import_are_rejected(self):
        self.assertEqual(self.request("/api/refresh", {}, {"Origin": "https://unrelated.example"})[0], 403)
        self.assertEqual(self.request("/api/isaac/import", {"id": self.row["id"], "version": "old", "stage_id": 0})[0], 400)
        self.assertEqual(self.request("/api/health", headers={"Host": "unrelated.example"})[0], 400)

    def test_lan_shares_catalog_without_exposing_local_operations(self):
        lan = AssetServer(("127.0.0.1", 0), backend=self.server,
                          lan_network=ipaddress.ip_network("127.0.0.0/8"),
                          lan_allow=extra_lan_networks(["10.20.2.30"]))
        worker = threading.Thread(target=lan.serve_forever, daemon=True)
        worker.start()
        url = f"http://127.0.0.1:{lan.server_port}"
        try:
            self.assertEqual(self.request("/api/health", url=url)[0], 200)
            _, body = self.request("/api/assets/" + self.row["id"], url=url)
            asset = json.loads(body)
            self.assertNotIn("path", asset)
            self.assertFalse(asset["importable"])
            _, body = self.request("/api/assets?limit=1&selected=" + self.row["id"], url=url)
            selection = json.loads(body)["selected_asset"]
            self.assertEqual(selection["id"], self.row["id"])
            self.assertNotIn("path", selection)
            self.assertFalse(selection["importable"])
            _, body = self.request("/api/isaac/status", url=url)
            self.assertTrue(json.loads(body)["read_only"])
            for route in ("/api/isaac/import", "/api/acquire", "/api/refresh", "/api/preview/refresh"):
                self.assertEqual(self.request(route, {}, url=url)[0], 403)
            self.assertTrue(lan.verify_request(None, ("10.20.2.30", 8080)))
            self.assertFalse(lan.verify_request(None, ("10.20.2.31", 8080)))
            self.assertFalse(lan.verify_request(None, ("192.168.10.11", 8080)))
            with self.assertRaises(ValueError):
                extra_lan_networks(["0.0.0.0/0"])
        finally:
            lan.shutdown()
            lan.server_close()
            worker.join()

    def test_generated_files_only_and_valid_range(self):
        directory = self.server.previews.directory(self.row)
        directory.mkdir(parents=True)
        (directory / "model.glb").write_bytes(b"glTF0123456789")
        prefix = f"/media/{self.row['id']}/{self.row['version']}/"
        status, body = self.request(prefix + "model.glb", headers={"Range": "bytes=0-3"})
        self.assertEqual((status, body), (206, b"glTF"))
        self.assertEqual(self.request(prefix + "../../README.md")[0], 400)
        self.assertEqual(self.request("/vendor/../../../README.md")[0], 400)
        self.assertEqual(self.request(prefix + "model.glb", headers={"Range": "bytes=999-1000"})[0], 416)


if __name__ == "__main__":
    unittest.main()
