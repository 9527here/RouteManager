"""同一采样步的 RGB、光轴深度、标定及来自场景碰撞体的双雷达点云。"""

from array import array

import numpy as np
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header

from .contract import DEPTH
from .frames import matrix
from .ros import FEEDBACK


def intrinsics(prim):
    def attr(n):
        return prim.GetAttribute(n).Get()

    w, h = map(int, attr("routeManager:resolution"))
    if attr("omni:lensdistortion:model") == "ftheta":
        # R4 的像素半径 → 入射角多项式，轴心焦距是该函数在 0 的导数的倒数。
        prefix = "omni:lensdistortion:ftheta:"
        d = [float(attr(prefix + f"k{i}")) for i in range(5)]
        fx = fy = 1.0 / d[1]
        cx, cy = list(attr(prefix + "opticalCenter"))
        model = "ftheta_radial_pixel_to_radian"
    else:
        prefix = "omni:lensdistortion:opencvPinhole:"
        fx, fy, cx, cy = [float(attr(prefix + n)) for n in ("fx", "fy", "cx", "cy")]
        if prim.HasAttribute("routeManager:cameraInfoD"):
            d = list(attr("routeManager:cameraInfoD"))
            model = "rational_polynomial"
        else:
            d = [float(attr(prefix + n)) for n in ("k1", "k2", "p1", "p2", "k3")]
            model = "plumb_bob"
    k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    return {
        "width": w,
        "height": h,
        "distortion_model": model,
        "d": d,
        "k": k,
        "r": list(np.eye(3).ravel()),
        "p": [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }


def bytes_field(data):
    result = array("B")
    result.frombytes(np.ascontiguousarray(data).tobytes())
    return result


def pack_image(header, pixels, code):
    h, w = pixels.shape[:2]
    return Image(
        header=header,
        height=h,
        width=w,
        encoding=code,
        is_bigendian=0,
        step=w * (3 if code == "rgb8" else 4),
        data=bytes_field(pixels),
    )


class Sensors:
    def __init__(
        self, w, frames, bridge, scan, cameras_enabled=True, depth_geometry=None
    ):
        import omni.physx
        import omni.replicator.core as rep
        from pxr import Gf, Sdf, UsdGeom

        self.scan_depth = None
        if depth_geometry is not None and cameras_enabled:
            from .survey_depth import SurveyDepth

            self.scan_depth = SurveyDepth(depth_geometry)
        self.rep = rep
        self.w, self.frames = w, frames
        self.cameras_enabled = cameras_enabled
        if cameras_enabled:
            rep.orchestrator.set_capture_on_play(False)
        self.cameras, self.calibration = {}, {}
        self.mounts = {}
        for role, prim in frames.cameras.items():
            info = intrinsics(prim)
            if self.scan_depth and role in DEPTH:
                self.scan_depth.add(role,info)
            self.calibration[role] = {
                **info,
                "depth": role in DEPTH,
                "publishing": cameras_enabled,
                "model": prim.GetAttribute("routeManager:model").Get(),
            }
            if not cameras_enabled:
                continue
            camera = UsdGeom.Camera.Define(w.stage, "/World/UnifiedCameras/" + role)
            camera.GetPrim().GetReferences().AddInternalReference(prim.GetPath())
            camera.GetPrim().CreateAttribute(
                "omni:sensor:tickRate", Sdf.ValueTypeNames.Float
            ).Set(0.0)
            camera.ClearXformOpOrder()
            operation = camera.AddTransformOp(opSuffix="feedback")
            operation.Set(Gf.Matrix4d(1.0))
            parent, optical = frames.fixed[role + "_optical"]
            self.mounts[role] = (
                w.links[parent],
                optical @ np.diag([1.0, -1.0, -1.0, 1.0]),
                operation,
            )
            product = rep.create.render_product(
                str(camera.GetPath()), (info["width"], info["height"])
            )
            prefix = f"/robot/sim/cameras/{role}/"
            outputs = {}
            for name, kind in (("rgb", "rgb"), ("depth", "distance_to_image_plane")):
                if name == "depth" and role not in DEPTH:
                    continue
                annot = rep.AnnotatorRegistry.get_annotator(kind)
                annot.attach([product])
                outputs[name] = (
                    annot,
                    bridge.node.create_publisher(Image, prefix + name, FEEDBACK),
                )
            info_pub = bridge.node.create_publisher(
                CameraInfo, prefix + "camera_info", FEEDBACK
            )
            self.cameras[role] = (product, outputs, CameraInfo(**info), info_pub)
            # 旁观视口也会驱动 Kit 更新。机载相机只在自己的采样步参与渲染。
            product.hydra_texture.set_updates_enabled(False)
        self.query = omni.physx.get_physx_scene_query_interface()
        self.clouds = {
            s: bridge.node.create_publisher(PointCloud2, topic, FEEDBACK)
            for s, topic in (("front", "/lidar_points"), ("rear", "/lidar_points_rear"))
        }
        self.scan = scan
        a, b, step = scan["azimuth_deg"]
        az, el = np.meshgrid(
            np.deg2rad(np.arange(a, b + step * 1e-7, step)),
            np.deg2rad(scan["elevation_deg"]),
        )
        self.rays = np.column_stack(
            (
                (np.cos(az) * np.cos(el)).ravel(),
                (np.sin(az) * np.cos(el)).ravel(),
                np.sin(el).ravel(),
            )
        )

    def images(self, t, warm=False):
        try:
            for product, _, _, _ in self.cameras.values():
                product.hydra_texture.set_updates_enabled(True)
            self._capture_images(t, warm)
        finally:
            for product, _, _, _ in self.cameras.values():
                product.hydra_texture.set_updates_enabled(False)

    def _capture_images(self, t, warm):
        import omni.physx
        from pxr import Gf

        links = self.w.arm.get_link_transforms()[0]
        optics = {}
        for role, (index, local, op) in self.mounts.items():
            world_from_camera = matrix(links[index]) @ local
            op.Set(Gf.Matrix4d(world_from_camera.T.tolist()))
            if self.scan_depth and role in DEPTH:
                optics[role]=world_from_camera@np.diag([1.,-1.,-1.,1.])
        omni.physx.get_physx_interface().update_transformations(
            False, True, True, False
        )
        clock = self.w.sim.get_simulation_time()
        for index in range(16 if warm else 1):
            self.rep.orchestrator.step(
                delta_time=0.0, pause_timeline=False, wait_for_render=True
            )
            data = []
            for role, (_, outputs, info, info_pub) in self.cameras.items():
                header = Header(stamp=t, frame_id=role + "_optical")
                group = []
                for name, (annot, publisher) in outputs.items():
                    raw = annot.get_data()
                    a = np.asarray(raw["data"] if isinstance(raw, dict) else raw)
                    if a.shape[:2] != (info.height, info.width):
                        break
                    if name == "rgb":
                        a = np.ascontiguousarray(a[:, :, :3], dtype=np.uint8)
                        if not a.any():
                            break
                    else:
                        a = np.asarray(a, dtype="<f4").reshape(info.height, info.width)
                        a = np.where(
                            np.isfinite(a) & (a > 0.0) & (a < 1.0e8), a, np.nan
                        ).astype("<f4")
                        if self.scan_depth:
                            a = self.scan_depth.merge(role, optics[role], a)
                    group.append(
                        (
                            publisher,
                            pack_image(header, a, "rgb8" if name == "rgb" else "32FC1"),
                        )
                    )
                if len(group) != len(outputs):
                    break
                info.header = header
                data.extend([*group, (info_pub, info)])
            else:
                if not warm or index >= 2:
                    if self.w.sim.get_simulation_time() != clock:
                        raise RuntimeError("相机采样跨越物理步")
                    for pub, msg in data:
                        pub.publish(msg)
                    return
        raise RuntimeError(f"同一物理帧的相机未准备好 {role}/{name} shape={a.shape}")

    def lidar(self, t):
        from power_eval.factory.scene import ROBOT_PRIM

        base = matrix(self.w.arm.get_link_transforms()[0, self.w.links["base_link"]])
        fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, n in enumerate(("x", "y", "z"))
        ]
        for side, pub in self.clouds.items():
            mount, local = self.frames.fixed[side + "_lidar"]
            _, parent = self.frames.fixed[mount]
            frame = base @ parent @ local
            directions = self.rays @ frame[:3, :3].T
            points = []
            origin = tuple(frame[:3, 3])
            for ray, direction in zip(self.rays, directions, strict=True):
                direction = tuple(direction)
                hit = self.query.raycast_closest(
                    origin, direction, self.scan["max_range_m"]
                )
                if not hit["hit"]:
                    continue
                distance = float(hit["distance"])
                if str(hit["collision"]).startswith(ROBOT_PRIM + "/"):
                    hits = []

                    def other(h, hits=hits):
                        if not str(h.collision).startswith(ROBOT_PRIM + "/"):
                            hits.append(float(h.distance))
                        return True

                    self.query.raycast_all(
                        origin, direction, self.scan["max_range_m"], other
                    )
                    if not hits:
                        continue
                    distance = min(hits)
                if self.scan["min_range_m"] <= distance <= self.scan["max_range_m"]:
                    points.append(ray * distance)
            xyz = np.asarray(points, dtype="<f4").reshape(-1, 3)
            pub.publish(
                PointCloud2(
                    header=Header(stamp=t, frame_id=side + "_lidar"),
                    height=1,
                    width=len(xyz),
                    fields=fields,
                    is_bigendian=False,
                    point_step=12,
                    row_step=12 * len(xyz),
                    data=bytes_field(xyz),
                    is_dense=bool(np.isfinite(xyz).all()),
                )
            )

    def close(self):
        for product, outputs, _, _ in self.cameras.values():
            for annot, _ in outputs.values():
                annot.detach([product])
            product.destroy()
