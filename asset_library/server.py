"""中文资产网站；只读编目、派生预览、向 Kit 主线程提交导入。"""
import argparse
import concurrent.futures
import ipaddress
import json
import mimetypes
import os
import re
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit

from .catalog import Catalog, ROOT, STATE, version_key, read_json
from .render_budget import has_render_memory
from .acquisition import AcquisitionJobs
from .asset_details import DetailJobs

UI = Path(__file__).with_name("ui")
PRIVATE_NETWORKS = tuple(ipaddress.ip_network(value) for value in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16"))


def lan_interface(value):
    if value == "auto":
        routes = json.loads(subprocess.check_output(["ip", "-j", "-4", "route", "show", "default"], text=True))
        for route in sorted(routes, key=lambda item: item.get("metric", 0)):
            if "dev" not in route:
                continue
            addresses = json.loads(subprocess.check_output(
                ["ip", "-j", "-4", "address", "show", "dev", route["dev"], "scope", "global"], text=True,
            ))
            for address in (item for device in addresses for item in device.get("addr_info", [])):
                interface = ipaddress.ip_interface(f"{address['local']}/{address['prefixlen']}")
                if any(interface.network.subnet_of(network) for network in PRIVATE_NETWORKS):
                    return interface
        raise ValueError("默认网卡没有局域网 IPv4 地址，可用 --lan 指定当前地址及掩码")
    interface = ipaddress.ip_interface(value)
    if not isinstance(interface, ipaddress.IPv4Interface) or not any(
            interface.network.subnet_of(network) for network in PRIVATE_NETWORKS):
        raise ValueError("--lan 需要私有 IPv4 地址与掩码，例如 192.168.1.20/24")
    return interface


def extra_lan_networks(values):
    networks = []
    for value in values:
        network = ipaddress.ip_network(value, strict=True)
        if not isinstance(network, ipaddress.IPv4Network) or not any(
                network.subnet_of(private) for private in PRIVATE_NETWORKS):
            raise ValueError(f"附加局域网来源需要私有 IPv4 地址或网段：{value}")
        networks.append(network)
    return tuple(networks)


def bridge_request(path="/status", payload=None, timeout=3):
    info = read_json(STATE / "bridge.json", {})
    if not info.get("token"):
        return {"connected": False, "ready": False, "reason": "请在 Isaac Sim 启用「中文资产搜索」扩展连接网站"}
    request = urllib.request.Request(f"http://127.0.0.1:{int(info['port'])}{path}",
                                     data=json.dumps(payload).encode() if payload is not None else None,
                                     headers={"Content-Type": "application/json", "X-Asset-Bridge": info["token"]})
    try:
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(request, timeout=timeout) as response:
            return json.load(response)
    except urllib.error.HTTPError as exc:
        return {"ok": False, "error": read_json_stream(exc).get("error", "Isaac Sim 拒绝了导入")}
    except (OSError, ValueError):
        return {"connected": False, "ready": False, "reason": "Isaac Sim 尚未连接，请启用或重新加载「中文资产搜索」扩展"}


def read_json_stream(stream):
    try:
        return json.load(stream)
    except ValueError:
        return {}


class PreviewJobs:
    def __init__(self):
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="asset-preview")
        self.jobs = {}
        self.lock = threading.Lock()

    @staticmethod
    def directory(row):
        return STATE / "previews" / row["id"] / row["version"]

    def cached(self, row, thumbnail_only):
        directory = self.directory(row)
        thumbnail = directory / "thumbnail.png"
        thumbnail_url = Catalog.thumbnail_url(row, thumbnail)
        if thumbnail_only:
            return {"state": "ready", "thumbnail_url": thumbnail_url} if thumbnail_url else None
        metadata = read_json(directory / "metadata.json")
        if metadata and (directory / "model.glb").is_file():
            stamp = (directory / "metadata.json").stat().st_mtime_ns
            return {"state": "ready", "metadata": metadata, "model_url": f"/media/{row['id']}/{row['version']}/model.glb?t={stamp}",
                    "thumbnail_url": thumbnail_url}
        return None

    def status(self, row, start=True, *, thumbnail_only=False):
        key = (row["id"], row["version"], thumbnail_only)
        with self.lock:
            cached = self.cached(row, thumbnail_only)
            if cached:
                return cached
            if not has_render_memory():
                return {"state": "queued", "reason": "工作站内存紧张，稍后自动重试"}
            job = self.jobs.get(key)
            if job is not None and job.done() and job.result().get("state") == "queued":
                self.jobs.pop(key)
                job = None
            if job is not None and job.done() and job.result().get("state") == "ready":
                # 缓存可被离线维护脚本重建；旧任务成功不等于当前文件仍在。
                cached = self.cached(row, thumbnail_only)
                if cached:
                    return cached
                self.jobs.pop(key)
                job = None
            if job is None and start:
                other = self.jobs.get((row["id"], row["version"], not thumbnail_only))
                if other is not None and other.done():
                    other = None
                if thumbnail_only:
                    if other is not None:
                        return {"state": "building"}
                    # 只接受一个可视区缩略图任务，滚动离开的卡片不堆积在队列中。
                    if any(mode and not task.done() for (_, _, mode), task in self.jobs.items()):
                        return {"state": "queued"}
                job = self.pool.submit(self.run, dict(row), thumbnail_only, other)
                self.jobs[key] = job
        if job is None:
            return {"state": "missing"}
        if not job.done():
            return {"state": "building" if job.running() else "queued"}
        return job.result()

    def refresh(self, row):
        keys = [(row["id"], row["version"], mode) for mode in (True, False)]
        with self.lock:
            if any(key in self.jobs and not self.jobs[key].done() for key in keys):
                raise ValueError("当前预览正在生成，请稍后再更新")
            for key in keys:
                self.jobs.pop(key, None)
            # 仅移除可重建的派生缓存，源模型与纹理保持原位。
            for name in ["metadata.json", "model.glb", "thumbnail.png", "error.log", "thumbnail-error.log"]:
                (self.directory(row) / name).unlink(missing_ok=True)
        return self.status(row)

    def run(self, row, thumbnail_only, prior):
        directory = self.directory(row)
        env = os.environ.copy()
        for key in ["PYTHONPATH", "LD_LIBRARY_PATH", "LD_PRELOAD", "PYTHONHOME"]:
            env.pop(key, None)
        try:
            if prior is not None:
                prior.result()
            command = [os.environ.get("ASSET_PREVIEW_PYTHON", sys.executable), "-m", "asset_library.preview_worker", row["preview_source"], str(directory)]
            command.append("--thumbnail-only" if thumbnail_only else "--reuse-thumbnail")
            if row.get("preview_root_prim"):
                command += ["--root-prim", row["preview_root_prim"]]
            if row.get("preview_mesh_budget"):
                command += ["--dense-mesh-budget", str(row["preview_mesh_budget"])]
            result = subprocess.run(command,
                                    cwd=ROOT, env=env, capture_output=True, text=True, timeout=180)
            if result.returncode == 75:
                return {"state": "queued", "reason": "工作站内存紧张，稍后自动重试"}
            if result.returncode < 0:
                return {"state": "error", "error": "预览子进程被终止，请在资源充足时重试"}
            if result.returncode:
                # USD 日志可很长；前端只展示具体失败原因，完整记录留本机缓存。
                directory.mkdir(parents=True, exist_ok=True)
                log = "thumbnail-error.log" if thumbnail_only else "error.log"
                (directory / log).write_text(result.stdout + "\n" + result.stderr)
                lines = [line for line in (result.stdout + result.stderr).splitlines() if line.strip()]
                message = next((line for line in reversed(lines) if any(x in line for x in ["Error", "错误", "失败", "无法", "不支持"])), "无法生成此资产的网页预览")
                for line in reversed(result.stdout.splitlines()):
                    try:
                        parsed = json.loads(line)
                        if isinstance(parsed, dict) and parsed.get("error"):
                            message = parsed["error"]
                            break
                    except ValueError:
                        continue
                return {"state": "error", "error": message[-350:]}
            return self.cached(row, thumbnail_only) or {"state": "error", "error": "预览未输出完整文件"}
        except subprocess.TimeoutExpired:
            return {"state": "error", "error": "资产预览超过 180 秒，请使用 Isaac Sim 查看原始模型"}
        except OSError as exc:
            return {"state": "error", "error": str(exc)}


class ArticulationJobs:
    def __init__(self, *, geometry=None):
        self.geometry = geometry
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1 if geometry else 2)
        self.jobs = {}
        self.lock = threading.Lock()

    def status(self, asset):
        if asset["availability"] != "local" or asset["category"] != "机器人":
            return {"state": "unavailable"}
        source = Path(asset["preview_source"])
        if source.suffix.lower() not in {".usd", ".usda", ".usdc", ".usdz"}:
            return {"state": "unavailable"}
        model = PreviewJobs.directory(asset) / "model.glb"
        try:
            stamp = model.stat().st_mtime_ns
        except FileNotFoundError:
            return {"state": "loading"}
        key = (asset["id"], asset["version"], stamp)
        with self.lock:
            job = self.jobs.get(key)
            if not job:
                self.jobs = {k: v for k, v in self.jobs.items() if k[:2] != key[:2]}
                job = self.jobs[key] = self.pool.submit(self.read, asset, model)
        return job.result() if job.done() else {"state": "loading"}

    def read(self, asset, model):
        output = model.with_name(f"{self.geometry}-v1-{model.stat().st_mtime_ns}.glb")
        media = {"state": "ready", "url": f"/media/{asset['id']}/{asset['version']}/{output.name}"}
        if self.geometry and output.is_file():
            return media
        command = [
            os.environ.get("ASSET_PREVIEW_PYTHON", sys.executable), "-m",
            {"guard": "asset_library.collision_guard", "colliders": "asset_library.collision_preview"}.get(self.geometry, "asset_library.articulation"),
            asset["preview_source"], str(output if self.geometry else model),
        ]
        if self.geometry == "guard":
            command.append(str(model))
        metadata = read_json(model.parent / "metadata.json", {})
        root = metadata.get("preview_root_prim", asset.get("preview_root_prim"))
        if root:
            command.extend(["--root", root])
        env = dict(os.environ, OPENBLAS_NUM_THREADS="1", PXR_WORK_THREAD_LIMIT="4")
        for name in ("PYTHONPATH", "LD_LIBRARY_PATH", "LD_PRELOAD", "PYTHONHOME"):
            env.pop(name, None)
        try:
            result = subprocess.run(command, cwd=ROOT, env=env, capture_output=True, text=True,
                                    timeout=90 if self.geometry else 25)
            if result.returncode:
                return {"state": "error", "error": "碰撞几何读取失败" if self.geometry else "无法建立 USD 关节和网页模型的对应关系"}
            rig = json.loads(result.stdout)
            if self.geometry:
                return media if rig["available"] else {"state": "unavailable", "error": "此模型没有可显示的碰撞几何"}
            return {"state": "ready", "rig": rig}
        except (OSError, ValueError, subprocess.TimeoutExpired):
            return {"state": "error", "error": "关节数据暂无法读取"}


class AssetServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, catalog=None, *, backend=None, lan_network=None, lan_allow=()):
        self.lan_network = lan_network
        self.lan_allow = tuple(lan_allow)
        self.backend = backend if backend is not None else self
        if self.backend is self:
            self.catalog = catalog or Catalog()
            self.catalog.refresh()
            self.previews = PreviewJobs()
            self.articulations = ArticulationJobs()
            self.colliders = ArticulationJobs(geometry="colliders")
            self.guard = ArticulationJobs(geometry="guard")
            self.details = DetailJobs()
            self.acquisitions = AcquisitionJobs(self)
            self.refresh_lock = threading.Lock()
        super().__init__(address, Handler)

    def verify_request(self, request, client_address):
        if self.lan_network is None:
            return True
        address = ipaddress.ip_address(client_address[0])
        return address in self.lan_network or any(address in network for network in self.lan_allow)

    def refresh_catalog(self):
        with self.refresh_lock:
            catalog = Catalog(self.catalog.library)
            summary = catalog.refresh()
            self.catalog = catalog
            return summary


class Handler(BaseHTTPRequestHandler):
    @property
    def backend(self):
        return self.server.backend

    @property
    def lan_read_only(self):
        return self.server.lan_network is not None

    def valid_host(self):
        address, port = self.server.server_address
        origins = {address, f"{address}:{port}"}
        if address == "127.0.0.1" and not self.lan_read_only:
            origins.update({"localhost", f"localhost:{port}"})
        return self.headers.get("Host", "").lower() in origins

    def public_asset(self, row):
        data = Catalog.public(row)
        if self.lan_read_only:
            data.pop("path", None)
            data["importable"] = False
        return data

    def log_message(self, fmt, *args):
        if args and str(args[1]) not in {"200", "304"}:
            print(fmt % args, flush=True)

    def log_request(self, code="-", size="-"):
        if self.lan_read_only and getattr(self, "path", "") in {"/", "/api/health"} and code == 200:
            print(f"局域网 {self.client_address[0]} {self.path} HTTP 200", flush=True)
        else:
            super().log_request(code, size)

    def json(self, data, status=200):
        body = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def file(self, path, cache=False):
        if not path.is_file():
            return self.json({"error": "文件不存在"}, 404)
        size = path.stat().st_size
        start, end = 0, size - 1
        range_header = self.headers.get("Range", "")
        if range_header:
            match = re.fullmatch(r"bytes=(\d+)-(\d*)", range_header)
            if not match:
                return self.json({"error": "不支持的文件范围"}, 416)
            start = int(match[1]); end = min(int(match[2]) if match[2] else end, end)
            if not 0 <= start <= end:
                return self.json({"error": "文件范围超出长度"}, 416)
        self.send_response(206 if range_header else 200)
        self.send_header("Content-Type", mimetypes.guess_type(path.name)[0] or "application/octet-stream")
        self.send_header("Content-Length", str(end - start + 1))
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cache-Control", "public, max-age=31536000, immutable" if cache else "no-cache")
        if range_header:
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.end_headers()
        with path.open("rb") as stream:
            stream.seek(start)
            remaining = end - start + 1
            while remaining:
                chunk = stream.read(min(1024 * 256, remaining))
                if not chunk:
                    break
                self.wfile.write(chunk)
                remaining -= len(chunk)

    def do_GET(self):
        try:
            if not self.valid_host():
                return self.json({"error": "请使用站点监听的地址访问"}, 400)
            parts = urlsplit(self.path)
            route = unquote(parts.path)
            params = {k: v[0] for k, v in parse_qs(parts.query).items()}
            if route == "/api/catalog":
                result = self.backend.catalog.summary()
                if self.lan_read_only:
                    result.pop("library_root", None)
                    result["warnings"] = ["部分资产来源暂不可用"] if result["warnings"] else []
                return self.json(result)
            if route == "/api/assets":
                args = {k: params.get(k, "") for k in ["query", "category", "source", "format", "layer", "availability"]}
                args.update(offset=max(0, int(params.get("offset", 0))), limit=min(100, max(1, int(params.get("limit", 36)))))
                result = self.backend.catalog.search(**args, selected_id=params.get("selected", ""))
                if self.lan_read_only:
                    result["assets"] = [self.public_asset(row) for row in result["assets"]]
                    if result.get("selected_asset"):
                        result["selected_asset"] = self.public_asset(result["selected_asset"])
                return self.json(result)
            if route == "/api/isaac/status":
                if self.lan_read_only:
                    return self.json({"connected": False, "ready": False, "read_only": True, "reason": "局域网浏览"})
                return self.json(bridge_request())
            if route == "/api/health":
                return self.json({"status": "ready", "assets": len(self.backend.catalog.assets)})
            if route.startswith("/api/assets/"):
                ident = route.removeprefix("/api/assets/")
                return self.json(self.public_asset(self.backend.catalog.get(ident)))
            if route.startswith("/api/thumbnail/"):
                row = self.backend.catalog.get(route.removeprefix("/api/thumbnail/"))
                if row["availability"] == "online":
                    return self.json({"state": "ready", "thumbnail_url": row["thumbnail_url"]})
                result = self.backend.previews.status(row, thumbnail_only=True)
                if self.lan_read_only and result["state"] == "error":
                    result = {"state": "error", "error": "此资产的缩略图暂不可用"}
                return self.json(result)
            if route.startswith("/api/preview/"):
                row = self.backend.catalog.get(route.removeprefix("/api/preview/"))
                if row["availability"] == "online":
                    return self.json({"state": "online", "thumbnail_url": row["thumbnail_url"]})
                result = self.backend.previews.status(row)
                if self.lan_read_only:
                    if result["state"] == "ready":
                        metadata = result["metadata"]
                        result = {**result, "metadata": {key: value for key, value in metadata.items()
                                  if key not in {"source", "warnings"}}}
                    elif result["state"] == "error":
                        result = {"state": "error", "error": "此资产的网页预览暂不可用"}
                return self.json(result)
            if route.startswith("/api/details/"):
                row = self.backend.catalog.get(route.removeprefix("/api/details/"))
                result = self.backend.details.status(row)
                if self.lan_read_only and result.get("details", {}).get("references"):
                    details = result["details"]
                    refs = details["references"]
                    result = {**result, "details": {**details, "references": {
                        **refs,
                        "layers": [Path(value).name for value in refs["layers"]],
                        "material_assets": [Path(value).name for value in refs["material_assets"]],
                        "warnings": ["USD 组合警告"] * len(refs["warnings"]),
                    }}}
                return self.json(result)
            if route.startswith("/api/articulation/"):
                row = self.backend.catalog.get(route.removeprefix("/api/articulation/"))
                return self.json(self.backend.articulations.status(row))
            if route.startswith("/api/guard/"):
                row = self.backend.catalog.get(route.removeprefix("/api/guard/"))
                return self.json(self.backend.guard.status(row))
            if route.startswith("/api/colliders/"):
                row = self.backend.catalog.get(route.removeprefix("/api/colliders/"))
                return self.json(self.backend.colliders.status(row))
            if route.startswith("/api/acquire/"):
                if self.lan_read_only:
                    return self.json({"error": "局域网入口仅浏览"}, 403)
                return self.json(self.backend.acquisitions.status(route.removeprefix("/api/acquire/")))
            if route.startswith("/media/"):
                chunks = route.strip("/").split("/")
                if len(chunks) != 4 or not (chunks[3] in {"model.glb", "thumbnail.png"} or
                                            re.fullmatch(r"(?:colliders|guard)-v1-[0-9]+\.glb", chunks[3])):
                    raise ValueError("无效预览文件")
                row = self.backend.catalog.get(chunks[1])
                if chunks[2] != row["version"]:
                    raise ValueError("资产版本已更新")
                return self.file(self.backend.previews.directory(row) / chunks[3], cache=True)
            if route.startswith("/vendor/"):
                base = (STATE / "vendor").resolve()
                target = (base / route.removeprefix("/vendor/")).resolve()
                if not target.is_relative_to(base) or target.suffix not in {".js", ""}:
                    raise ValueError("无效依赖文件")
                return self.file(target, cache=True)
            if route == "/":
                return self.file(UI / "index.html")
            if route == "/robot":
                return self.file(UI / "robot.html")
            if route in {"/app.css", "/app.js", "/viewer.js", "/details.js", "/robot-joints.js",
                         "/workbench.css", "/workbench.js", "/joint-map.js", "/collision-guard.js"}:
                return self.file(UI / route[1:])
            self.json({"error": "页面不存在"}, 404)
        except (KeyError, ValueError, OSError) as exc:
            self.json({"error": str(exc)}, 400)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):
        try:
            if self.lan_read_only:
                return self.json({"error": "局域网入口仅浏览，操作请在服务器本机执行"}, 403)
            if not self.valid_host():
                return self.json({"error": "请使用站点监听的地址访问"}, 400)
            origin = self.headers.get("Origin")
            if origin and urlsplit(origin).netloc != self.headers.get("Host"):
                return self.json({"error": "仅接受本站提交的操作"}, 403)
            if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
                return self.json({"error": "操作必须使用 JSON"}, 415)
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 16384:
                raise ValueError("请求过大或为空")
            data = json.loads(self.rfile.read(length))
            if self.path == "/api/refresh":
                return self.json(self.server.refresh_catalog())
            if self.path == "/api/acquire":
                row = self.server.catalog.get(data["id"])
                if row["availability"] != "online":
                    raise ValueError("该资产已在本机")
                return self.json(self.server.acquisitions.start(row))
            if self.path == "/api/isaac/import":
                row = self.server.catalog.get(data["id"])
                if not row["importable"]:
                    raise ValueError("请先将该模型下载到本机")
                if data.get("version") != row["version"] or version_key(Path(row["path"])) != row["version"]:
                    raise ValueError("资产已更新，请刷新目录后再导入")
                result = bridge_request("/import", {"name": row["name"], "prim_name": "asset_" + row["id"], "path": row["path"], "source": row["source"], "stage_id": data.get("stage_id")}, timeout=185)
                STATE.mkdir(parents=True, exist_ok=True)
                record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "asset_id": row["id"], "version": row["version"], "result": result}
                with (STATE / "import_history.jsonl").open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(record, ensure_ascii=False) + "\n")
                return self.json(result, 200 if result.get("ok") else 409)
            if self.path == "/api/preview/refresh":
                row = self.server.catalog.get(data["id"])
                if row["availability"] == "online":
                    raise ValueError("在线资产使用官方预览图")
                return self.json(self.server.previews.refresh(row))
            self.json({"error": "操作不存在"}, 404)
        except (ValueError, KeyError, OSError) as exc:
            self.json({"error": str(exc)}, 400)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=18790)
    parser.add_argument("--lan", nargs="?", const="auto", metavar="IPv4/掩码",
                        help="新增局域网浏览入口，默认使用主网卡和其当前网段")
    parser.add_argument("--lan-allow", action="append", default=[], metavar="IPv4[/掩码]",
                        help="追加可路由的内网浏览客户端，可重复指定")
    args = parser.parse_args()
    try:
        interface = lan_interface(args.lan) if args.lan else None
        configured = os.environ.get("ROUTE_MANAGER_ASSET_LAN_ALLOW", "").split(",")
        allowed = extra_lan_networks(args.lan_allow + [value.strip() for value in configured if value.strip()])
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.error(str(error))
    server = AssetServer(("127.0.0.1", args.port))
    lan_server = None
    try:
        if interface:
            lan_server = AssetServer(
                (str(interface.ip), server.server_port), backend=server, lan_network=interface.network, lan_allow=allowed,
            )
            threading.Thread(target=lan_server.serve_forever, daemon=True, name="asset-library-lan").start()
            print(f"局域网浏览：http://{interface.ip}:{server.server_port}/ · 访问网段 {interface.network}", flush=True)
            if allowed:
                print("附加局域网来源：" + ", ".join(map(str, allowed)), flush=True)
        print(f"中文资产库：http://127.0.0.1:{server.server_port}/ · {len(server.catalog.assets)} 项资产", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if lan_server is not None:
            lan_server.shutdown()
            lan_server.server_close()
        server.server_close()


if __name__ == "__main__":
    main()
