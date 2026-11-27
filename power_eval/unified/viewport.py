"""在仿真主线程刷新原生视口。网页预览来自同一个视口的帧缓冲。"""

import asyncio
import ctypes
import io
import json
import os
import time
from collections import defaultdict

import numpy as np
from PIL import Image

from power_eval.protocol import atomic_json

from .contract import stamp

WINDOW_TITLE = "H012 原动力柜演示"
VIEWS = {
    "side": "机械臂侧视",
    "button": "按钮近景",
    "gallery": "管廊工位",
    "row": "双柜暂存",
    "conveyor": "输送线",
    "receiving": "收货月台",
}


class DemoViewport:
    def __init__(self, world, episode, folder, feed, fast_view=False):
        import carb.windowing
        import omni.appwindow
        import omni.physx
        import omni.usd
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Gf, Usd, UsdGeom

        self.world, self.episode, self.folder = world, episode, folder
        self.feed = feed
        self.fast_view = fast_view
        self.sections = defaultdict(float)
        self.native_frames = 0
        self.stats_start = None
        self.raw = None
        self.context = omni.usd.get_context()
        self.stage_id = self.context.get_stage_id()
        self.api = get_active_viewport()
        if not self.api:
            raise RuntimeError("未创建 Isaac Sim 原生视口")
        is_lijia = bool(world.stage.GetPrimAtPath("/World/LijiaScan"))
        window=omni.appwindow.get_default_app_window().get_window()
        carb.windowing.acquire_windowing_interface().set_window_title(window,"礼嘉 3DGS · H012 与双柜" if is_lijia else WINDOW_TITLE)
        self.frame_subscription = self.api.subscribe_to_frame_change(self._present)
        self.physx = omni.physx.get_physx_interface()
        self.paths = {}
        self.last_draw = self.last_shot = self.request_time = 0
        self.capture = None
        self.completed = None
        self.requested_shot = None
        self.settled_frame = 0
        self.last_pose = None
        self.last_physics = -1
        self.serial = 0
        self.camera = "side"
        self.mode = "auto"
        self.last_episode = None
        self.closeup = False
        self.last_focus = 0
        self.device = next(iter(episode.devices), None)
        transform = episode.cabinet_matrices.get(self.device, np.eye(4))
        with Usd.EditContext(world.stage, world.stage.GetSessionLayer()):
            for key, eye, target, focal in (
                ("side", (1.85, 3.2, 1.60), (0.58, 0.08, 0.91), 23.0),
                ("button", (0.70, 0.43, 1.30), (0.222, 0.125, 1.147), 31.0),
                ("conveyor", (10.1, -6.6, 1.65), (9.28, -0.37, 0.64), 16.5),
                ("receiving", (24.2, -6.1, 4.03), (29.7, -6.1, 4.03), 28.0),
            ):
                camera = UsdGeom.Camera.Define(world.stage, "/World/Viewer/" + key)
                basis = transform if key in ("side", "button") else np.eye(4)
                pos = Gf.Vec3d(*(basis @ [*eye, 1.0])[:3])
                look = Gf.Vec3d(*(basis @ [*target, 1.0])[:3])
                up = Gf.Vec3d(*basis[:3, 2])
                camera.AddTransformOp().Set(
                    Gf.Matrix4d().SetLookAt(pos, look, up).GetInverse()
                )
                camera.CreateFocalLengthAttr(focal)
                camera.CreateClippingRangeAttr((0.025, 160.0))
                self.paths[key] = camera.GetPath()
        for key, name in (("gallery", "Gallery"), ("row", "SwitchgearAisle")):
            prim = world.stage.GetPrimAtPath("/World/Cameras/" + name)
            if prim and prim.IsA(UsdGeom.Camera):
                self.paths[key] = prim.GetPath()
        if is_lijia:
            self.paths["conveyor"] = world.stage.GetPrimAtPath(
                "/World/Cameras/Aisle"
            ).GetPath()
            self.paths["receiving"] = world.stage.GetPrimAtPath(
                "/World/Cameras/Overview"
            ).GetPath()
            spare = next(
                (d["id"] for d in episode.layout["devices"] if d["type"] == "GGD_D3"),
                None,
            )
            if spare:
                transform = episode.cabinet_matrices[spare]
                eye = (transform @ np.array([3.10, 0.42, 1.29, 1]))[:3]
                target = (transform @ np.array([-0.13, 0, 1.02, 1]))[:3]
                with Usd.EditContext(world.stage, world.stage.GetSessionLayer()):
                    camera = UsdGeom.Camera.Define(world.stage, "/World/Viewer/D3")
                    camera.MakeMatrixXform().Set(
                        Gf.Matrix4d()
                        .SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
                        .GetInverse()
                    )
                    camera.CreateFocalLengthAttr(15.5)
                    self.paths["row"] = camera.GetPath()
        self.api.camera_path = self.paths["side"]

    def _present(self, *_):
        self.native_frames += 1

    def stats(self):
        now, ns = time.monotonic(), self.episode.physical_ns()
        if self.stats_start is None:
            self.sections.clear()
            self.stats_start = now, ns, self.native_frames, self.serial
            return
        wall, sim, native, previews = self.stats_start
        span = now - wall
        if span < 5.0:
            return
        report = {
            "wall_seconds": span,
            "rtf": (ns - sim) / 1e9 / span,
            "viewport_fps": (self.native_frames - native) / span,
            "kit_fps": float(self.api.fps),
            "preview_fps": (self.serial - previews) / span,
            "wall_percent": {
                key: 100 * elapsed / span for key, elapsed in self.sections.items()
            },
            "robot_cameras_enabled": not self.fast_view,
        }
        self.feed.performance = report
        atomic_json(self.folder / "performance.json", report)
        self.stats_start = now, ns, self.native_frames, self.serial
        self.sections.clear()

    def _pixels(self, buffer, size, width, height, byte_format):
        # Kit 回调返回的显存读回指针仅在本次回调有效，先复制再交给 JPEG 编码。
        if size != width * height * 4 or not width or not height:
            return
        try:
            raw = memoryview(buffer).cast("B").tobytes()
        except TypeError:
            pointer = ctypes.pythonapi.PyCapsule_GetPointer
            pointer.argtypes = (ctypes.py_object, ctypes.c_char_p)
            pointer.restype = ctypes.c_void_p
            address = pointer(buffer, None)
            if not address:
                return
            raw = ctypes.string_at(address, size)
        name = str(byte_format).upper()
        self.raw = (
            raw,
            width,
            height,
            "BGRA" if "B8G8R8" in name or "BGRA" in name else "RGBA",
        )

    def _publish_frame(self, key, at_ns):
        raw, width, height, fmt = self.raw
        frame = Image.frombytes("RGBA", (width, height), raw, "raw", fmt).convert("RGB")
        frame.thumbnail((960, 720))
        if max(hi for _, hi in frame.getextrema()) <= 12:
            return
        encoded = io.BytesIO()
        frame.save(encoded, format="JPEG", quality=82)
        jpeg = encoded.getvalue()
        self.serial += 1
        meta = {
            "frame": self.serial,
            "episode_id": key[0],
            "events": key[1],
            "view": self.camera,
            "mode": self.mode,
            "stamp": stamp(at_ns),
            "size": list(frame.size),
        }
        self.feed.publish(jpeg, meta)
        if self.completed != key:
            # 只将状态转折点写到数据盘，连续网页画面通过内存流传送。
            target = self.folder / ".viewport.jpg"
            target.write_bytes(jpeg)
            os.replace(target, self.folder / "viewport.jpg")
            if self.camera in VIEWS:
                (self.episode.audit / f"view_{key[1]}_{self.camera}.jpg").write_bytes(
                    jpeg
                )
            atomic_json(self.folder / "viewport.json", meta)
        self.completed = key

    def update(self, paused=False, faulted=False):
        from omni.kit.viewport.utility import capture_viewport_to_buffer
        from pxr import UsdGeom

        now = time.monotonic()
        if self.context.get_stage_id() != self.stage_id:
            raise RuntimeError("桌面窗口已切换场景，请从网页重新打开原动力柜演示。")
        if faulted:
            if now - self.last_draw >= 0.1:
                self.world.app.update()
                self.last_draw = time.monotonic()
            return
        ns = self.episode.physical_ns()
        if now - self.last_draw < (1 / 30 if self.fast_view else 0.10) or (
            not paused
            and ns - self.last_physics < (8_000_000 if self.fast_view else 33_000_000)
        ):
            return
        self.last_physics = ns
        focus = self.folder / "focus"
        if focus.is_file() and focus.stat().st_mtime_ns != self.last_focus:
            import carb.windowing
            import omni.appwindow

            self.last_focus = focus.stat().st_mtime_ns
            window = omni.appwindow.get_default_app_window().get_window()
            if window:
                windowing = carb.windowing.acquire_windowing_interface()
                if windowing.is_window_minimized(window):
                    windowing.restore_window(window)
                windowing.focus_window(window)
        if self.last_episode != self.episode.id:
            self.last_episode = self.episode.id
            self.closeup = False
            if self.mode == "auto":
                self.api.camera_path = self.paths["side"]
        request = self.folder / "view_request.json"
        if request.is_file() and request.stat().st_mtime_ns != self.request_time:
            self.request_time = request.stat().st_mtime_ns
            view = json.loads(request.read_text())["view"]
            if view == "auto" or view in self.paths:
                self.mode = view
                self.api.camera_path = self.paths[
                    ("button" if self.closeup else "side") if view == "auto" else view
                ]
        if self.device and self.mode == "auto" and not self.closeup:
            poses = self.world.arm.get_link_transforms()[0]
            pads = [poses[self.world.links[name], :3] for name in self.world.pads]
            face, _ = self.episode.devices[self.device].face()
            if (
                self.episode.events
                or np.linalg.norm(np.mean(pads, axis=0) - face) < 0.16
            ):
                self.closeup = True
                self.api.camera_path = self.paths["button"]
        self.camera = next(
            (k for k, p in self.paths.items() if p == self.api.camera_path), "custom"
        )
        self.physx.update_transformations(False, True, True, False)
        self.world.app.update()
        # 慢 GPU 上一次刷新本身即可超过 100 ms，避免每一个物理子步都再次渲染。
        self.last_draw = now if self.fast_view else time.monotonic()
        if not self.world.app.is_running():
            return
        # 窗口始终刷新；只有网页在看或机构状态变化时才落一张预览。
        key = (self.episode.id, len(self.episode.events), self.camera, self.mode)
        if key != self.requested_shot:
            self.requested_shot = key
            # Kit 先更新 camera_path，再交付新视角的帧。静止时也必须等流水线清空。
            self.settled_frame = self.native_frames + 4
            self.last_pose = None
        if self.capture:
            task, at_key, at_ns = self.capture
            if not task.done():
                return
            self.capture = None
            try:
                task.result()
                if key == at_key and self.raw is not None:
                    self._publish_frame(key, at_ns)
            except (OSError, RuntimeError, ValueError) as exc:
                print("原生视口抓图暂不可用", exc, flush=True)
            self.raw = None
        has_reader = self.feed.readers > 0
        if self.native_frames < self.settled_frame:
            return
        if (key == self.completed and not has_reader) or now - self.last_shot < 1 / 15:
            return
        camera = self.world.stage.GetPrimAtPath(self.api.camera_path)
        if not camera:
            return
        pose = np.concatenate(
            (
                self.world.arm.get_dof_positions()[0],
                self.world.arm.get_root_transforms()[0],
                np.asarray(
                    UsdGeom.XformCache().GetLocalToWorldTransform(camera)
                ).ravel(),
            )
        )
        if (
            key == self.completed
            and self.last_pose is not None
            and np.max(np.abs(pose - self.last_pose)) < 0.0008
            and now - self.last_shot < 1.0
        ):
            return
        self.last_pose = pose
        self.last_shot = now
        capture = capture_viewport_to_buffer(self.api, self._pixels)
        self.capture = (
            asyncio.ensure_future(capture.wait_for_result(completion_frames=0)),
            key,
            ns,
        )
