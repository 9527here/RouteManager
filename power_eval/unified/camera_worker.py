"""独立 Kit 进程从只读物理快照渲染机载相机，通过继承的 Unix 套接字交付原图。"""

import argparse
import os
import sys
import traceback
from multiprocessing.connection import Connection
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace

import numpy as np


class _RenderPublisher:
    """复用机载相机的按需判定，不创建 ROS 节点或 DDS 发布端。"""

    def __init__(self):
        self.subscribed = False

    def get_subscription_count(self):
        return int(self.subscribed)

    def publish(self, _message):
        raise RuntimeError("独立渲染进程不能发布 ROS 消息")


class CameraWorker:
    def __init__(self, app, config):
        import omni.timeline
        import omni.usd
        from pxr import Gf, Sdf, UsdGeom, UsdPhysics

        from .sensors import Sensors

        self.gf = Gf
        self.sdf = Sdf
        self.usd_geom = UsdGeom
        self.stamp_ns = 0
        self.episode_id = None
        self.transform_ops = {}
        self.transform_values = {}
        self.attributes = {}
        self.attribute_values = {}
        self.relationships = {}
        self.relationship_targets = {}
        self.transform_paths = None
        self.attribute_paths = None
        self.relationship_paths = None
        context = omni.usd.get_context()
        scene = Path(config["scene"]).resolve(strict=True)
        if not context.open_stage(str(scene)):
            raise RuntimeError(f"渲染进程无法打开场景 {scene}")
        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline.pause()
        self.timeline.commit()
        self.stage = context.get_stage()
        self.stage.SetEditTarget(self.stage.GetSessionLayer())
        physics_scenes = [str(prim.GetPath()) for prim in self.stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
        for path in dict.fromkeys([*config.get("disable_prims", ()), *physics_scenes]):
            prim = self.stage.GetPrimAtPath(path)
            if not prim or not prim.SetActive(False):
                raise RuntimeError(f"渲染进程无法停用场景逻辑 {path}")
        for _ in range(8):
            app.update()

        camera_paths = config["camera_paths"]
        cameras = {role: self.stage.GetPrimAtPath(path) for role, path in camera_paths.items()}
        if not cameras or any(not prim.IsA(UsdGeom.Camera) for prim in cameras.values()):
            raise RuntimeError("独立渲染场景缺少请求的相机 Prim")
        self.camera_indices = {role: index for index, role in enumerate(cameras)}
        self.camera_poses = np.zeros((1, len(cameras), 7), dtype=np.float64)
        self.camera_poses[:, :, 6] = 1.0
        # 快照给出实际 USD 相机世界位姿。用固定的光学坐标转换使 Sensors 按原方式挂载与校验。
        optical = np.diag([1.0, -1.0, -1.0, 1.0])
        frames = SimpleNamespace(cameras=cameras, fixed={
            role + "_optical": (role, optical) for role in cameras
        })
        world = SimpleNamespace(
            stage=self.stage,
            links=self.camera_indices,
            arm=SimpleNamespace(get_link_transforms=lambda: self.camera_poses),
            sim=SimpleNamespace(get_simulation_time=lambda: self.stamp_ns / 1_000_000_000),
        )
        bridge = SimpleNamespace(node=SimpleNamespace(create_publisher=lambda *_: _RenderPublisher()))
        options = dict(config.get("sensor_options", {}))
        if options.get("rgbd_mode", "individual") != "individual":
            raise ValueError("独立渲染只接受独立 RGB-D 渲染产品")
        options.update(cameras_enabled=True, camera_policy="on-demand", reuse_resident_cameras=True)
        self.sensors = Sensors(
            world, frames, bridge, {"azimuth_deg": (0.0, 0.0, 1.0), "elevation_deg": (0.0,)}, **options,
        )
        self.prewarmed_roles = tuple(dict.fromkeys(config.get("prewarm_roles", ())))
        startup = config.get("startup_snapshot")
        if startup is not None:
            self._apply_snapshot(startup, self.prewarmed_roles)
            self.episode_id = startup.get("episode_id")
        if self.prewarmed_roles:
            if startup is None:
                raise ValueError("独立渲染预热需要启动回合的物理快照")
            self.sensors.prewarm(self.prewarmed_roles, self._time())

    def _time(self):
        from builtin_interfaces.msg import Time

        sec, nanosec = divmod(self.stamp_ns, 1_000_000_000)
        return Time(sec=sec, nanosec=nanosec)

    def _set_transform(self, path, values):
        matrix = np.asarray(values, dtype=np.float64)
        if matrix.shape != (16,) or not np.isfinite(matrix).all():
            raise ValueError(f"非法的刚体世界变换 {path}")
        encoded = tuple(matrix)
        if self.transform_values.get(path) == encoded:
            return
        op = self.transform_ops.get(path)
        if op is None:
            prim = self.stage.GetPrimAtPath(path)
            xform = self.usd_geom.Xformable(prim)
            if not xform or prim.IsInstanceProxy():
                raise RuntimeError(f"独立渲染快照缺少可写的刚体 {path}")
            op = xform.AddTransformOp(opSuffix="physicalSnapshot")
            if not xform.SetXformOpOrder([op], resetXformStack=True):
                raise RuntimeError(f"无法设置渲染刚体的世界变换 {path}")
            self.transform_ops[path] = op
        if not op.Set(self.gf.Matrix4d(matrix.reshape(4, 4).tolist())):
            raise RuntimeError(f"无法应用渲染刚体的世界变换 {path}")
        self.transform_values[path] = encoded

    def _set_attribute(self, path, value):
        if path in self.attribute_values and value == self.attribute_values[path]:
            return
        attr = self.attributes.get(path)
        if attr is None:
            attr = self.stage.GetAttributeAtPath(path)
            if not attr:
                raise RuntimeError(f"渲染场景缺少快照外观属性 {path}")
            self.attributes[path] = attr
        converted = value
        if isinstance(value, (list, tuple)):
            current = attr.Get()
            if isinstance(current, (self.gf.Vec3f, self.gf.Vec3d)):
                converted = type(current)(*value)
            else:
                converted = tuple(value)
        if not attr.Set(converted):
            raise RuntimeError(f"无法应用渲染快照外观属性 {path}")
        self.attribute_values[path] = value

    def _set_relationship(self, path, targets):
        targets = tuple(targets)
        if self.relationship_targets.get(path) == targets:
            return
        relationship = self.relationships.get(path)
        if relationship is None:
            relationship = self.stage.GetRelationshipAtPath(path)
            if not relationship:
                raise RuntimeError(f"渲染场景缺少快照关系 {path}")
            self.relationships[path] = relationship
        if not relationship.SetTargets([self.sdf.Path(target) for target in targets]):
            raise RuntimeError(f"无法应用渲染快照关系 {path}")
        self.relationship_targets[path] = targets

    def _apply_snapshot(self, request, roles):
        self.stamp_ns = request["stamp_ns"]
        if type(self.stamp_ns) is not int or self.stamp_ns < 0:
            raise ValueError("渲染快照需要有效的仿真纳秒时间戳")
        poses = request["camera_poses"]
        for role in roles:
            pose = np.asarray(poses[role], dtype=np.float64)
            if pose.shape != (7,) or not np.isfinite(pose).all() or not np.isclose(np.linalg.norm(pose[3:]), 1):
                raise ValueError(f"非法的相机世界位姿 {role}")
            self.camera_poses[0, self.camera_indices[role]] = pose
        transforms = dict(request["transforms"])
        attributes = dict(request.get("attributes", ()))
        relationships = dict(request.get("relationships", ()))
        paths = (set(transforms), set(attributes), set(relationships))
        if self.transform_paths is None:
            self.transform_paths, self.attribute_paths, self.relationship_paths = paths
        if paths != (self.transform_paths, self.attribute_paths, self.relationship_paths):
            raise ValueError("独立渲染需要每次提供相同路径集合的完整场景快照")
        for path, values in transforms.items():
            self._set_transform(path, values)
        for path, value in attributes.items():
            self._set_attribute(path, value)
        for path, targets in relationships.items():
            self._set_relationship(path, targets)

    def render(self, request):
        channels = {role: set(names) for role, names in request["channels"].items() if names}
        episode_id = request["episode_id"]
        if not isinstance(episode_id, str) or not episode_id:
            raise ValueError("渲染快照需要回合标识")
        reset = request.get("reset", False) or (self.episode_id is not None and self.episode_id != episode_id)
        self._apply_snapshot(request, channels)
        self.episode_id = episode_id
        for role, requested in channels.items():
            if not requested <= self.sensors.cameras[role][1].keys():
                raise ValueError(f"未配置渲染快照的图像通道 {role}/{sorted(requested)}")
        for role, (_, outputs, _, _) in self.sensors.cameras.items():
            requested = channels.get(role, ())
            for name, (_, publisher) in outputs.items():
                publisher.subscribed = name in requested

        images = {}

        def collect(_time, frames, _wrist):
            for header, outputs, _, _ in frames:
                images[header.frame_id.removesuffix("_optical")] = {
                    "rgb" if encoding == "rgb8" else "depth": pixels for _, pixels, encoding in outputs
                }

        started = perf_counter()
        previously_rendered = self.sensors.render_steps
        timeline_time = self.timeline.get_current_time()
        ready = self.sensors.images(self._time(), warm=reset, submit=collect)
        if self.timeline.is_playing() or self.timeline.get_current_time() != timeline_time:
            raise RuntimeError("独立渲染时间线未保持暂停")
        if ready and {role: set(values) for role, values in images.items()} != channels:
            raise RuntimeError("独立渲染没有生成完整的同戳相机图组")
        response = {
            "status": "frame" if ready else "unready",
            "episode_id": episode_id,
            "stamp_ns": self.stamp_ns,
            "images": images,
            "capture_wall_s": perf_counter() - started,
            "render_wait_s": self.sensors.last_render_wait_s if self.sensors.render_steps != previously_rendered else 0.0,
            "render_steps": self.sensors.render_steps,
            "native_frames_by_role": self.sensors.rendered_by_role.copy(),
            "issue": self.sensors.last_capture_issue,
        }
        return response

    def close(self):
        self.sensors.close()


def _run(connection):
    from isaacsim import SimulationApp

    config = connection.recv()
    app = SimulationApp({
        "headless": True,
        "hide_ui": True,
        "disable_viewport_updates": True,
        "width": 1280,
        "height": 720,
        "renderer": "RayTracedLighting",
        "extra_args": [
            "--/exts/isaacsim.physics.newton/auto_switch_on_startup=false",
            "--/exts/isaacsim.core.simulation_manager/default_engine=physx",
            "--/app/hydraEngine/waitIdle=true",
            "--/app/renderer/waitIdle=true",
        ],
    })
    worker, exit_code = None, 0
    try:
        sys.path.insert(0, os.environ["H012_ROS_BINDINGS"])
        worker = CameraWorker(app, config)
        connection.send({
            "status": "ready",
            "calibration": worker.sensors.calibration,
            "startup_prewarm_roles": worker.prewarmed_roles,
            "render_steps": worker.sensors.render_steps,
            "native_frames_by_role": worker.sensors.rendered_by_role.copy(),
        })
        while app.is_running():
            request = connection.recv()
            if request is None:
                break
            connection.send(worker.render(request))
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        exit_code = 1
        _send_error(connection, exc)
    finally:
        try:
            if worker is not None:
                worker.close()
        finally:
            app.close(wait_for_replicator=False, exit_code=exit_code)
    return exit_code


def _send_error(connection, exc):
    traceback.print_exc()
    try:
        connection.send({"status": "error", "error": str(exc)})
    except (EOFError, OSError):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fd", type=int, required=True, help="父进程传入的专用套接字文件描述符")
    args = parser.parse_args()
    with Connection(args.fd) as connection:
        try:
            return _run(connection)
        except (EOFError, BrokenPipeError):
            return 0
        except Exception as exc:
            _send_error(connection, exc)
            return 1


if __name__ == "__main__":
    raise SystemExit(main())
