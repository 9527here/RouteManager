"""物理线程复制曝光状态，独立 Kit 进程渲染。IPC 与结果等待由后台线程负责。"""

import socket
import subprocess
import sys
import threading
from multiprocessing.connection import Connection

import numpy as np
from scipy.spatial.transform import Rotation


class CameraSnapshot:
    def __init__(self, world, episode, sensors, device_paths):
        from pxr import Usd, UsdGeom

        self.world = world
        self.robot_paths = tuple(map(str, world.arm.link_paths[0]))
        d3 = episode.d3
        self.d3 = d3.view if d3 else None
        self.d3_paths = tuple(map(str, self.d3.link_paths[0])) if self.d3 is not None else ()
        self.rigid = {path: view for device in episode.devices.values() for path, view in device.views.items()}
        self.paths = (*self.robot_paths, *self.d3_paths, *self.rigid)
        if len(set(self.paths)) != len(self.paths):
            raise ValueError("相机场景包含重复的刚体路径")
        cache = UsdGeom.XformCache()
        self.scales = np.array([
            np.linalg.norm(np.asarray(cache.GetLocalToWorldTransform(world.stage.GetPrimAtPath(path)))[:3, :3], axis=1)
            for path in self.paths
        ])
        self.mounts = {role: (index, local) for role, (index, local, _) in sensors.mounts.items()}
        self.attributes = []
        self.relationships = []
        self.disable_prims = [str(world.root.GetPath().AppendChild("ROS2"))]
        for device in episode.devices.values():
            self.disable_prims.append(device.indicator.signal + "/OnPhysicalPress")
            self.attributes.append(world.stage.GetAttributeAtPath(device.indicator.surface + ".inputs:emissiveColor"))
            for target in device.indicator.targets:
                path = f"{device.indicator.cabinet}/{target}_Base/{target}/EvaluationLight.inputs:intensity"
                self.attributes.append(world.stage.GetAttributeAtPath(path))
        if d3:
            root = world.stage.GetPrimAtPath(device_paths[d3.key])
            self.disable_prims.extend(str(root.GetPath().AppendChild(name)) for name in
                                      ("ControlDetents", "MainACBreakerLogic", "LampFeedback"))
            for prim in Usd.PrimRange(root):
                if prim.GetName() != "CoreCylinder":
                    continue
                relationship = prim.GetRelationship("material:binding")
                if relationship:
                    self.relationships.append(relationship)

    def freeze(self, stamp_ns, channels):
        robot = self.world.arm.get_link_transforms()[0]
        moving = [robot]
        if self.d3 is not None:
            moving.append(self.d3.get_link_transforms()[0])
        moving.extend(view.get_transforms() for view in self.rigid.values())
        poses = np.concatenate(moving)
        transforms = np.tile(np.eye(4), (len(poses), 1, 1))
        transforms[:, :3, :3] = Rotation.from_quat(poses[:, 3:]).as_matrix()
        transforms[:, :3, 3] = poses[:, :3]
        camera_poses = {}
        for role in channels:
            index, local = self.mounts[role]
            camera = transforms[index] @ local
            camera_poses[role] = [*camera[:3, 3], *Rotation.from_matrix(camera[:3, :3]).as_quat()]
        transforms[:, :3, :3] *= self.scales[:, None, :]
        attributes = []
        for attr in self.attributes:
            value = attr.Get()
            attributes.append((str(attr.GetPath()), value if isinstance(value, (str, int, float)) else tuple(value)))
        return {
            "stamp_ns": stamp_ns, "channels": channels, "camera_poses": camera_poses,
            "transforms": list(zip(self.paths, transforms.transpose(0, 2, 1).reshape(-1, 16).tolist(), strict=True)),
            "attributes": attributes,
            "relationships": [(str(rel.GetPath()), list(map(str, rel.GetTargets()))) for rel in self.relationships],
        }


class CameraProcess:
    def __init__(self, config):
        sock, peer = socket.socketpair()
        try:
            self.process = subprocess.Popen(
                [sys.executable, "-m", "power_eval.unified.camera_worker", "--fd", str(peer.fileno())],
                pass_fds=(peer.fileno(),),
            )
        except BaseException:
            sock.close()
            raise
        finally:
            peer.close()
        self.socket = sock
        self.conn = Connection(sock.fileno())
        self.condition = threading.Condition()
        self.pending = self.completed = self.thread = None
        self.busy = self.closed = False
        self.generation = 0
        self.error = None
        try:
            self.conn.send(config)
            if not self.conn.poll(120):
                raise TimeoutError("独立相机进程启动超时")
            ready = self.conn.recv()
            if ready["status"] != "ready":
                raise RuntimeError(ready.get("error", "独立相机进程启动失败"))
            self.calibration = ready["calibration"]
            self.thread = threading.Thread(target=self._exchange, name="camera-ipc", daemon=True)
            self.thread.start()
        except BaseException:
            self.close()
            raise

    def available(self):
        with self.condition:
            return not (self.busy or self.completed or self.closed or self.error)

    def submit(self, snapshot, metadata):
        with self.condition:
            self.busy = True
            self.pending = (self.generation, snapshot, metadata)
            self.condition.notify()

    def poll(self):
        with self.condition:
            result, self.completed = self.completed, None
            return result, self.error

    def reset(self):
        with self.condition:
            self.generation += 1
            self.completed = None

    def _exchange(self):
        try:
            while True:
                with self.condition:
                    self.condition.wait_for(lambda: self.closed or self.pending is not None)
                    if self.closed:
                        self.conn.send(None)
                        return
                    (generation, snapshot, metadata), self.pending = self.pending, None
                self.conn.send(snapshot)
                response = self.conn.recv()
                if response["status"] not in ("frame", "unready") or response["stamp_ns"] != snapshot["stamp_ns"]:
                    raise RuntimeError(response.get("error", "独立相机返回了未知或不匹配的曝光时间"))
                with self.condition:
                    self.busy = False
                    if generation == self.generation:
                        self.completed = (snapshot["channels"], metadata, response)
        except Exception as exc:
            with self.condition:
                if not self.closed:
                    self.error = str(exc) or type(exc).__name__

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify()
        if self.thread is not None:
            self.thread.join(timeout=3)
        self.socket.detach()  # multiprocessing Connection 独占关闭这一文件描述符。
        self.conn.close()
        if self.process.poll() is None:
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
