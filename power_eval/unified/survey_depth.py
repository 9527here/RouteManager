"""把可见机器人/柜的 RTX Z 与同一光心对实扫静态表面的最近命中合成。"""

import cv2
import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation


@wp.kernel
def _query(
    mesh: wp.uint64,
    eye: wp.vec3,
    orientation: wp.quat,
    local: wp.array(dtype=wp.vec3),
    output: wp.array(dtype=wp.float32),
):
    i = wp.tid()
    ray = local[i]
    hit = wp.mesh_query_ray(mesh, eye, wp.quat_rotate(orientation, ray), 200.0)
    z = wp.float32(0.0)
    if hit.result:
        z = hit.t * ray[2]
    output[i] = z


class SurveyDepth:
    def __init__(self, path):
        self.device = wp.get_preferred_device()
        with np.load(path, allow_pickle=False) as data:
            self.points = wp.array(
                np.ascontiguousarray(data["points"], dtype="f"), dtype=wp.vec3, device=self.device
            )
            self.indices = wp.array(
                np.ascontiguousarray(data["faces"].ravel(), dtype="i"),
                dtype=wp.int32,
                device=self.device,
            )
        self.surface = wp.Mesh(self.points, self.indices)
        self.rays = {}

    def add(self, role, info):
        width, height = info["width"], info["height"]
        yy, xx = np.mgrid[:height, :width]
        pixels = np.column_stack((xx.ravel(), yy.ravel())).astype("f").reshape(-1, 1, 2)
        k = np.asarray(info["k"], dtype="d").reshape(3, 3)
        uv = cv2.undistortPoints(pixels, k, np.asarray(info["d"], dtype="d")).reshape(-1, 2)
        rays = np.column_stack((uv, np.ones(len(uv), dtype="f")))
        rays /= np.linalg.norm(rays, axis=1)[:, None]
        self.rays[role] = (
            wp.array(rays, dtype=wp.vec3, device=self.device),
            wp.empty(len(uv), dtype=wp.float32, device=self.device),
        )

    def query_device(self, role, world_from_optical):
        rays, out = self.rays[role]
        q = Rotation.from_matrix(world_from_optical[:3, :3]).as_quat()
        wp.launch(
            _query,
            dim=len(rays),
            inputs=[self.surface.id, wp.vec3(*world_from_optical[:3, 3]), wp.quat(*q), rays, out],
            device=self.device,
        )
        return out

    def merge(self, role, world_from_optical, native):
        static = self.query_device(role, world_from_optical).numpy().reshape(native.shape)
        static = np.where(static > 0.0, static, np.nan)
        return np.fmin(native, static).astype("<f4", copy=False)
