"""编辑器桥：HTTP 线程排队，只有 Kit 更新线程读写场景。"""
import asyncio
import json
import os
import queue
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace

from .catalog import ROOT, STATE, LIBRARY, FORMATS, D3_PACKAGE, SIMPEOPLE_ROOT


class KitBridge:
    def __init__(self, importer, editable):
        self.importer, self.editable = importer, editable
        self.token = secrets.token_urlsafe(32)
        self.pending = queue.Queue(maxsize=1)
        self.active = None
        self.state = {"connected": True, "ready": False, "reason": "正在读取场景"}
        self.updated = 0
        self.closed = False
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def reply(self, status, value):
                body = json.dumps(value, ensure_ascii=False).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def authorized(self):
                return secrets.compare_digest(self.headers.get("X-Asset-Bridge", ""), bridge.token)

            def do_GET(self):
                if not self.authorized():
                    return self.reply(403, {"error": "连接凭据不匹配"})
                self.reply(200, bridge.state)

            def do_POST(self):
                if self.path != "/import" or not self.authorized():
                    return self.reply(403, {"error": "导入请求未授权"})
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 < length < 16384:
                        raise ValueError("导入请求过大或为空")
                    payload = json.loads(self.rfile.read(length))
                    path = Path(payload["path"]).resolve(strict=True)
                    allowed = [LIBRARY.resolve(), D3_PACKAGE.parent.resolve(), (ROOT / "assets").resolve(), (ROOT / "outputs").resolve(), STATE.resolve()]
                    allowed.append((SIMPEOPLE_ROOT / "assets/cache/behavior/Characters").resolve())
                    if not path.is_file() or path.suffix.lower() not in FORMATS or not any(path.is_relative_to(root) for root in allowed):
                        raise ValueError("该文件不在已连接资产库中")
                    if bridge.active or not bridge.pending.empty():
                        return self.reply(409, {"error": "Isaac Sim 正在处理上一项导入"})
                    item = {"payload": payload, "event": threading.Event(), "result": None}
                    bridge.pending.put_nowait(item)
                    if not item["event"].wait(180):
                        item["cancelled"] = True
                        return self.reply(504, {"error": "Isaac Sim 导入等待超时，请查看编辑器"})
                    result = item["result"]
                    self.reply(200 if result.get("ok") else 409, result)
                except (ValueError, KeyError, OSError, queue.Full) as exc:
                    self.reply(400, {"error": str(exc)})

        self.server = ThreadingHTTPServer(("127.0.0.1", int(os.environ.get("ROUTE_MANAGER_ASSET_BRIDGE_PORT", "18791"))), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, name="asset-library-bridge", daemon=True)
        self.thread.start()
        STATE.mkdir(parents=True, exist_ok=True)
        self.info = STATE / "bridge.json"
        temp = self.info.with_suffix(".tmp")
        temp.write_text(json.dumps({"port": self.server.server_port, "token": self.token, "pid": os.getpid()}))
        temp.chmod(0o600)
        temp.replace(self.info)
        # 订阅仅消费任务，不步进物理；异步转换也只让正常 app.update 驱动。
        import omni.kit.app
        self.subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self.update, name="中文资产网站导入")

    def update(self, event):
        if self.closed:
            return
        if time.monotonic() - self.updated > 1:
            import omni.usd
            context = omni.usd.get_context()
            stage = context.get_stage()
            try:
                self.editable(context)
                self.state = dict(connected=True, ready=True, stage_id=context.get_stage_id(),
                                  stage=stage.GetRootLayer().identifier, reason="已连接，可以导入")
            except ValueError as exc:
                self.state = dict(connected=True, ready=False, stage_id=context.get_stage_id(),
                                  stage=stage.GetRootLayer().identifier if stage else "", reason=str(exc))
            self.updated = time.monotonic()
        if self.active is None and not self.pending.empty():
            item = self.pending.get_nowait()
            if not item.get("cancelled"):
                self.active = asyncio.ensure_future(self.consume(item))

    async def consume(self, item):
        try:
            import omni.usd
            from pxr import Usd, Sdf, UsdGeom, Gf
            payload = item["payload"]
            context = omni.usd.get_context()
            self.editable(context)
            stage_id = context.get_stage_id()
            if str(payload.get("stage_id")) != str(stage_id):
                raise ValueError("场景已切换，请重新选择导入")
            path = Path(payload["path"])
            if path.suffix.lower() in {".glb", ".obj", ".stl"}:
                import omni.kit.app
                manager = omni.kit.app.get_app().get_extension_manager()
                manager.set_extension_enabled_immediate("omni.kit.asset_converter", True)
                import omni.kit.asset_converter as converter
                import hashlib
                signature = hashlib.sha256(f"{path}:{path.stat().st_mtime_ns}".encode()).hexdigest()[:20]
                dest = STATE / "imports" / signature / "asset.usd"
                dest.parent.mkdir(parents=True, exist_ok=True)
                if not dest.is_file():
                    options = converter.AssetConverterContext()
                    options.ignore_camera = options.ignore_light = True
                    options.use_meter_as_world_unit = True
                    task = converter.get_instance().create_converter_task(str(path), str(dest), None, options)
                    if not await task.wait_until_finished():
                        raise ValueError("Isaac Sim 模型转换失败，请查看控制台")
                    converted = Usd.Stage.Open(str(dest))
                    if not converted.GetDefaultPrim():
                        roots = list(converted.GetPseudoRoot().GetChildren())
                        if not roots:
                            raise ValueError("转换文件没有可引用物体")
                        converted.SetDefaultPrim(roots[0])
                        converted.GetRootLayer().Save()
                path = dest
            if self.closed or item.get("cancelled"):
                raise ValueError("导入已取消")
            if stage_id != context.get_stage_id():
                raise ValueError("准备期间场景已切换，未导入资产")
            self.editable(context)
            import omni.kit.commands
            import omni.kit.undo
            import carb.settings
            source_stage = Usd.Stage.Open(str(path))
            if not source_stage or not source_stage.GetDefaultPrim():
                raise ValueError("资产缺少可引用的默认物体")
            if source_stage.GetCompositionErrors():
                raise ValueError("资产有未解析的 USD 引用，请先补齐依赖后导入")
            source_units = UsdGeom.GetStageMetersPerUnit(source_stage)
            target_units = UsdGeom.GetStageMetersPerUnit(context.get_stage())
            source_up = str(UsdGeom.GetStageUpAxis(source_stage))
            target_up = str(UsdGeom.GetStageUpAxis(context.get_stage()))
            native_rotates = bool(carb.settings.get_settings().get("/exts/omni.usd/commands/rotateOnCreatingReference")) and source_stage.GetDefaultPrim().IsA(UsdGeom.Xform)
            source_name = payload.get("source", "本地资产库")
            asset = SimpleNamespace(name=payload.get("prim_name", "ImportedAsset"),
                                    source="NVIDIA SimReady" if source_name.startswith("NVIDIA SimReady") else source_name)
            # 独立根组避免把导入物体挂进 defaultPrim 指向的机器人关节树。
            with omni.kit.undo.group():
                if not context.get_stage().GetPrimAtPath("/AssetLibrary"):
                    ok, _ = omni.kit.commands.execute("CreatePrim", prim_path="/AssetLibrary", prim_type="Xform")
                    if not ok:
                        raise ValueError("无法创建资产导入分组")
                    context.get_stage().GetPrimAtPath("/AssetLibrary").SetDisplayName("资产库导入")
                target = self.importer(asset, path, context, parent_path="/AssetLibrary")
                imported = context.get_stage().GetPrimAtPath(target)
                correction = Gf.Matrix4d(1)
                if source_up != target_up and not native_rotates:
                    correction.SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 90 if source_up == "Y" else -90))
                correction = correction * Gf.Matrix4d().SetScale(source_units / target_units)
                if correction != Gf.Matrix4d(1):
                    transform = UsdGeom.Xformable(imported).GetLocalTransformation() * correction
                    ok, _ = omni.kit.commands.execute("TransformPrim", path=target, new_transform_matrix=transform)
                    if not ok:
                        raise ValueError("资产单位与坐标转换未完成")
            prim = context.get_stage().GetPrimAtPath(target)
            if not prim or not prim.HasAuthoredReferences():
                raise ValueError("导入命令没有生成有效资产引用，请查看编辑器")
            geometry_count = sum(p.IsA(UsdGeom.Gprim) for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()))
            if not geometry_count:
                omni.kit.commands.execute("DeletePrims", paths=[str(target)])
                raise ValueError("引用没有加载可见几何，请检查资产依赖")
            prim.SetDisplayName(payload["name"])
            item["result"] = dict(ok=True, prim_path=str(target), name=payload["name"], stage_id=stage_id,
                                  source_path=str(path), geometry_count=geometry_count,
                                  source_units=source_units, stage_units=target_units, source_up=source_up, stage_up=target_up)
        except asyncio.CancelledError:
            item["result"] = dict(ok=False, error="导入已随编辑器连接关闭而取消")
        except Exception as exc:
            item["result"] = dict(ok=False, error=str(exc))
        finally:
            item["event"].set()
            self.active = None

    def close(self):
        self.closed = True
        if self.subscription:
            self.subscription.unsubscribe()
            self.subscription = None
        if self.active:
            self.active.cancel()
        while not self.pending.empty():
            item = self.pending.get_nowait()
            item["result"] = {"ok": False, "error": "Isaac Sim 连接已关闭"}
            item["event"].set()
        self.server.shutdown()
        self.server.server_close()
        try:
            info = json.loads(self.info.read_text())
            if info.get("token") == self.token:
                self.info.unlink()
        except (OSError, ValueError):
            pass
