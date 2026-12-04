"""同一采样步的 RGB、光轴深度、标定及来自场景碰撞体的双雷达点云。"""

from array import array
from copy import copy
from time import perf_counter

import numpy as np
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header

from power_eval.camera_optics import configure_camera_resolution
from power_eval.wrist_preview import WRIST_PREVIEW_SIZE

from .contract import DEPTH
from .frames import matrix
from .ros import FEEDBACK

RIGHT_WRIST_SUPERSAMPLE_SIZE = (1708, 960)
RIGHT_WRIST_1080P_SIZE = (1440, 1080)
LEFT_WRIST_720P_4_3_SIZE = (960, 720)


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


def half_resolution_info(info):
    # Pillow 缩放以像素中心采样。保持 CameraInfo 与缩小的 RGB/深度对齐。
    pixel_transform = np.array([[0.5, 0.0, -0.25], [0.0, 0.5, -0.25], [0.0, 0.0, 1.0]])
    return {
        **info,
        "width": info["width"] // 2,
        "height": info["height"] // 2,
        "k": (pixel_transform @ np.asarray(info["k"]).reshape(3, 3)).ravel().tolist(),
        "p": (pixel_transform @ np.asarray(info["p"]).reshape(3, 4)).ravel().tolist(),
    }


def _enable_native_rendering(stage, product):
    from pxr import Sdf, Usd

    # 按各机位渲染产品的像素尺寸原生着色，避免 DLSS 从更低分辨率放大。
    prim = stage.GetPrimAtPath(product.path)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for schema in ("OmniRtxPostDebugSettingsAPI_1", "OmniRtxSettingsRtAdvancedAPI_1"):
            if not prim.ApplyAPI(schema):
                raise RuntimeError(f"渲染产品 {product.path} 不能应用 RTX 架构 {schema}")
        for attr in ("omni:rtx:post:aa:op", "omni:rtx:post:dlss:execMode"):
            prim.CreateAttribute(attr, Sdf.ValueTypeNames.Token, custom=False).Set("rtxaa")
        prim.CreateAttribute("omni:rtx:post:dlss:manualScaling", Sdf.ValueTypeNames.Float, custom=False).Set(1.0)


class Sensors:
    def __init__(
        self, w, frames, bridge, scan, cameras_enabled=True, depth_geometry=None,
        rgbd_mode="individual", camera_policy="continuous", reuse_resident_cameras=False,
        wrist_720p=False, right_wrist_2x480=False, right_wrist_1080p=False,
        all_cameras_1080p=False, external_render=False,
    ):
        if right_wrist_2x480 and right_wrist_1080p:
            raise ValueError("右腕 2× 480p 和 1080p 模式不能同时启用")
        wrist_override = wrist_720p or right_wrist_2x480 or right_wrist_1080p
        if all_cameras_1080p and wrist_override:
            raise ValueError("全机位和单独腕部分辨率不能同时指定")
        if (all_cameras_1080p or wrist_override) and (not cameras_enabled or rgbd_mode != "individual"):
            raise ValueError("相机分辨率覆盖需要启用独立的机载相机产品")

        import omni.physx
        from pxr import Gf, Sdf, UsdGeom

        rep = None
        if not external_render:
            import omni.replicator.core as rep

        self.scan_depth = None
        if depth_geometry is not None and cameras_enabled and not external_render:
            from .survey_depth import SurveyDepth

            self.scan_depth = SurveyDepth(depth_geometry)
        self.rep = rep
        self.w, self.frames = w, frames
        self.cameras_enabled = cameras_enabled
        self.camera_policy = camera_policy if cameras_enabled else "off"
        self.reuse_resident_cameras = reuse_resident_cameras
        self.active_roles = set()
        self._enabled_roles = set()
        self._warm_draws = {}
        self._render_observers = []
        self.rendered_by_role = {}
        self.render_steps = 0
        self.skipped_samples = 0
        self.last_capture_issue = None
        self.last_render_wait_s = 0.0
        self.max_render_wait_s = 0.0
        self.last_image_ns = None
        if cameras_enabled and not external_render:
            rep.orchestrator.set_capture_on_play(False)
        self.cameras, self.calibration = {}, {}
        self.render_sizes = {}
        self.mounts = {}
        self.products = []
        self.rgbd_batch = None
        batch_paths = {}
        batch_roles = ()
        native_wrist_size = RIGHT_WRIST_1080P_SIZE if right_wrist_1080p else RIGHT_WRIST_SUPERSAMPLE_SIZE
        if rgbd_mode != "individual":
            from .tiled_rgbd import RgbdReadback

            if not cameras_enabled or self.scan_depth is None:
                raise ValueError("三路批量渲染需要启用礼嘉实景机载相机")
            batch_roles = RgbdReadback.roles
        for role, prim in frames.cameras.items():
            supersample = right_wrist_2x480 and role == "right_wrist"
            native_wrist = role == "right_wrist" and (right_wrist_2x480 or right_wrist_1080p)
            native = all_cameras_1080p or native_wrist
            calibration_prim = prim
            if cameras_enabled:
                camera = UsdGeom.Camera.Define(w.stage, "/World/UnifiedCameras/" + role)
                camera.GetPrim().GetReferences().AddInternalReference(prim.GetPath())
                if native or (wrist_720p and role in ("left_wrist", "right_wrist")):
                    size = WRIST_PREVIEW_SIZE
                    if all_cameras_1080p:
                        width, height = prim.GetAttribute("routeManager:resolution").Get()
                        size = (round(width * 1080 / height), 1080)
                    elif native_wrist:
                        size = native_wrist_size
                    elif right_wrist_1080p:
                        # 双腕同时指定输出高度时，保留原标定的 4:3 视野。
                        size = LEFT_WRIST_720P_4_3_SIZE
                    configure_camera_resolution(camera, size)
                    calibration_prim = camera.GetPrim()
            info = intrinsics(calibration_prim)
            render_size = (info["width"], info["height"])
            self.render_sizes[role] = render_size
            if supersample:
                info = half_resolution_info(info)
            if self.scan_depth and role in DEPTH:
                self.scan_depth.add(role,info)
            self.calibration[role] = {
                **info,
                "depth": role in DEPTH,
                "publishing": cameras_enabled,
                "model": prim.GetAttribute("routeManager:model").Get(),
            }
            if supersample:
                self.calibration[role].update(render_width=render_size[0], render_height=render_size[1],
                                              supersample_scale=2)
            if not cameras_enabled:
                continue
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
            product = None
            if role in batch_roles:
                batch_paths[role] = str(camera.GetPath())
            elif not external_render:
                product = rep.create.render_product(str(camera.GetPath()), render_size)
                self.products.append(product)
                if native:
                    _enable_native_rendering(w.stage, product)
            prefix = f"/robot/sim/cameras/{role}/"
            outputs = {}
            for name, kind in (("rgb", "rgb"), ("depth", "distance_to_image_plane")):
                if name == "depth" and role not in DEPTH:
                    continue
                annot = None
                if product is not None:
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
            if product is not None:
                product.hydra_texture.set_updates_enabled(False)
                if self.camera_policy == "on-demand":
                    import carb.eventdispatcher
                    import omni.hydratexture

                    self.rendered_by_role[role] = 0
                    self._render_observers.append(carb.eventdispatcher.get_eventdispatcher().observe_event(
                        observer_name="H012 camera " + role,
                        event_name=omni.hydratexture.GLOBAL_EVENT_DRAWABLE_CHANGED,
                        filter=product.hydra_texture.get_event_key(),
                        on_event=lambda event, role=role: self._count_render(role),
                    ))
        if batch_roles:
            self.rgbd_batch = RgbdReadback(rep, batch_paths, self.calibration, self.scan_depth, tiled=rgbd_mode == "tiled-rgbd")
            self.products.extend(self.rgbd_batch.products)
        self.role_samples = dict.fromkeys(self.cameras, 0)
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

    def _count_render(self, role):
        self.rendered_by_role[role] += 1

    def _set_render_roles(self, roles):
        # 先接入本次所需的产品，再停用其余机位。纯物理步不泵渲染器，可继续复用驻留的纹理。
        for role in roles - self._enabled_roles:
            self.cameras[role][0].hydra_texture.updates_enabled = True
            self._enabled_roles.add(role)
        for role in self._enabled_roles - roles:
            self.cameras[role][0].hydra_texture.updates_enabled = False
            self._enabled_roles.remove(role)
            # 暂停绘制不会销毁产品。已预热的读回可复用，但每次仍要等当前物理步的新绘制。
            if not self.reuse_resident_cameras or self._warm_draws.get(role, 0) < 2:
                self._warm_draws.pop(role, None)

    def suspend_demand(self):
        if self.camera_policy == "on-demand":
            self._set_render_roles(set())
            self.active_roles.clear()

    def prewarm(self, roles, t):
        """在工位开始接收指令前预热所选相机，不向 ROS 或网页发送启动帧。"""
        roles = tuple(dict.fromkeys(roles))
        if not roles:
            return
        if self.camera_policy != "on-demand" or not set(roles) <= self.cameras.keys():
            raise ValueError("启动预热需要已配置的按需相机")
        previously_enabled = self._enabled_roles.copy()
        try:
            # 逐路启用渲染产品，复现运行时单路订阅的渲染路径。
            for role in roles:
                self._set_render_roles({role})
                outputs = self.cameras[role][1]
                if not self._capture_images(t, True, {role: set(outputs)}, incremental=True, validate_only=True):
                    raise RuntimeError(f"启动相机 {role} 预热未就绪：{self.last_capture_issue}")
                self._warm_draws[role] = 2
        finally:
            self._set_render_roles(previously_enabled)

    def images(self, t, warm=False, before_render=None, *, preview=None, submit=None):
        # DDS 图像订阅和腕部网页可共享一帧。只读内参不唤醒纹理。
        continuous = self.camera_policy == "continuous"
        if warm:
            # 回合重置可以在纹理仍然驻留、无人订阅时发生。
            self._warm_draws.clear()
        channels = {}
        for role, (_, outputs, info, info_pub) in self.cameras.items():
            requested = {name for name, (_, pub) in outputs.items()
                         if continuous or pub.get_subscription_count() > 0}
            if requested:
                channels[role] = requested
            elif info_pub.get_subscription_count() > 0:
                info.header = Header(stamp=t, frame_id=role + "_optical")
                info_pub.publish(info)
        published_roles = tuple(channels)
        preview_options = {}
        if preview is not None:
            wrist = channels.setdefault("right_wrist", set())
            preview_options = {"preview": preview, "publish_wrist_rgb": "rgb" in wrist}
            wrist.add("rgb")
        roles = set(channels)
        resumed = roles - self.active_roles
        self.active_roles = roles
        if continuous:
            try:
                for product in self.products:
                    product.hydra_texture.set_updates_enabled(True)
                self._capture_images(t, warm or bool(resumed), channels, **preview_options)
            finally:
                for product in self.products:
                    product.hydra_texture.set_updates_enabled(False)
        else:
            if not roles:
                # 无人收图时不推进 Kit 渲染，保留驻留纹理和已经完成的预热。
                return False
            if not self.reuse_resident_cameras:
                for role in resumed:
                    self._warm_draws.pop(role, None)
            try:
                self._set_render_roles(roles)
                warming = {role for role in roles if self._warm_draws.get(role, 0) < 2}
                if before_render is not None:
                    before_render()
                ready = self._capture_images(
                    t, False, channels, incremental=True, discard=bool(warming),
                    submit=submit, **preview_options,
                )
                if ready:
                    for role in warming:
                        self._warm_draws[role] = self._warm_draws.get(role, 0) + 1
                if warming or not ready:
                    self.skipped_samples += 1
                    return False
            except Exception:
                self.suspend_demand()
                raise
        if continuous or submit is None:
            self.record_delivery(t, published_roles)
        return True

    def record_delivery(self, t, roles):
        """主线程记录已经送出的完整帧组。"""
        self.last_image_ns = t.sec * 1_000_000_000 + t.nanosec
        for role in roles:
            self.role_samples[role] += 1

    def camera_state(self, sample_ns):
        return {"policy": self.camera_policy, "active_roles": sorted(self.active_roles),
                "sample_stamp_ns": sample_ns, "last_image_stamp_ns": self.last_image_ns,
                "render_steps": self.render_steps, "published_by_role": self.role_samples.copy(),
                "skipped_samples": self.skipped_samples, "last_capture_issue": self.last_capture_issue,
                "last_render_wait_s": self.last_render_wait_s, "max_render_wait_s": self.max_render_wait_s,
                "native_frames_by_role": self.rendered_by_role.copy()}

    def _capture_images(self, t, warm, channels, *, incremental=False, discard=False,
                        preview=None, publish_wrist_rgb=True, submit=None, validate_only=False):
        import omni.physx
        from pxr import Gf

        links = self.w.arm.get_link_transforms()[0]
        optics = {}
        for role in channels:
            index, local, op = self.mounts[role]
            world_from_camera = matrix(links[index]) @ local
            op.Set(Gf.Matrix4d(world_from_camera.T.tolist()))
            if self.scan_depth and role in DEPTH:
                optics[role]=world_from_camera@np.diag([1.,-1.,-1.,1.])
        omni.physx.get_physx_interface().update_transformations(
            False, True, True, False
        )
        clock = self.w.sim.get_simulation_time()
        if incremental and round(clock * 1_000_000_000) != t.sec * 1_000_000_000 + t.nanosec:
            raise RuntimeError("相机采样时间与物理步不匹配")
        issue = "等待相机预热"
        startup_draws = 0
        # 正常按需采样每次最多等一次 Replicator。连续模式和启动预热可以在同一物理步重试。
        for index in range(16 if warm else 1):
            native_before = {role: self.rendered_by_role[role] for role in channels} if incremental else {}
            self.render_steps += 1
            started = perf_counter()
            self.rep.orchestrator.step(
                delta_time=0.0, pause_timeline=False, wait_for_render=True
            )
            self.last_render_wait_s = perf_counter() - started
            self.max_render_wait_s = max(self.max_render_wait_s, self.last_render_wait_s)
            if self.w.sim.get_simulation_time() != clock:
                raise RuntimeError("相机采样跨越物理步")
            missing = [role for role, count in native_before.items() if self.rendered_by_role[role] == count]
            if missing:
                issue = f"未收到新绘制：{', '.join(missing)}"
                continue
            if validate_only and startup_draws < 2:
                startup_draws += 1
                continue
            if discard:
                self.last_capture_issue = issue
                return True
            batched = self.rgbd_batch.read(optics) if self.rgbd_batch else {}
            if batched is None:
                issue = "批量 RGB 或深度图集为空"
                continue
            data = []
            wrist_rgb = None
            for role, requested in channels.items():
                _, outputs, info, info_pub = self.cameras[role]
                render_w, render_h = self.render_sizes[role]
                resize = (render_w, render_h) != (info.width, info.height)
                header = Header(stamp=t, frame_id=role + "_optical")
                group = []
                for name, (annot, publisher) in outputs.items():
                    if name not in requested:
                        continue
                    if role in batched:
                        a = batched[role][name]
                    else:
                        raw = annot.get_data()
                        a = np.asarray(raw["data"] if isinstance(raw, dict) else raw)
                    if a.shape[:2] != (render_h, render_w):
                        issue = f"{role}/{name} 形状 {a.shape}"
                        break
                    if name == "rgb":
                        rgb = a[:, :, :3]
                        a = np.ascontiguousarray(rgb, dtype=np.uint8)
                        if submit is not None and np.shares_memory(a, rgb):
                            a = a.copy()
                        if not a.any():
                            issue = f"{role} RGB 全黑"
                            break
                        if resize:
                            from PIL import Image as PillowImage

                            a = np.asarray(PillowImage.fromarray(a).resize(
                                (info.width, info.height), PillowImage.Resampling.LANCZOS,
                            ))
                        if role == "right_wrist" and preview is not None:
                            wrist_rgb = a
                            if not publish_wrist_rgb:
                                continue
                    elif role not in batched:
                        a = np.asarray(a, dtype="<f4").reshape(render_h, render_w)
                        if resize:
                            # 最近邻与 Pillow 2× 缩放使用相同的采样中心，不混合物体边缘的深度。
                            a = a[1::2, 1::2]
                        a = np.where(
                            np.isfinite(a) & (a > 0.0) & (a < 1.0e8), a, np.nan
                        ).astype("<f4")
                        if self.scan_depth:
                            a = self.scan_depth.merge(role, optics[role], a)
                    if validate_only:
                        if name == "depth" and not np.isfinite(a).any():
                            issue = f"{role} 无有效深度"
                            break
                        continue
                    encoding = "rgb8" if name == "rgb" else "32FC1"
                    group.append((publisher, a, encoding))
                else:
                    if group:
                        camera_info = copy(info) if submit is not None else info
                        camera_info.header = header
                        data.append((header, tuple(group), info_pub, camera_info))
                    continue
                break
            else:
                if not warm or index >= 2:
                    if self.w.sim.get_simulation_time() != clock:
                        raise RuntimeError("相机采样跨越物理步")
                    self.last_capture_issue = None
                    if validate_only:
                        return True
                    if submit is not None:
                        submit(t, tuple(data), wrist_rgb)
                    else:
                        for header, outputs, info_pub, camera_info in data:
                            for publisher, pixels, encoding in outputs:
                                publisher.publish(pack_image(header, pixels, encoding))
                            info_pub.publish(camera_info)
                        if wrist_rgb is not None:
                            preview(t, wrist_rgb)
                    return True
        self.last_capture_issue = issue
        if incremental:
            return False
        raise RuntimeError(f"同一物理帧的相机数据未就绪：{issue}")

    def lidar(self, t, only_subscribed=False):
        from power_eval.factory.scene import ROBOT_PRIM

        publishers = {
            side: pub for side, pub in self.clouds.items()
            if not only_subscribed or pub.get_subscription_count()
        }
        if not publishers:
            return
        base = matrix(self.w.arm.get_link_transforms()[0, self.w.links["base_link"]])
        fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, n in enumerate(("x", "y", "z"))
        ]
        for side, pub in publishers.items():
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
        self._render_observers.clear()
        if self.rgbd_batch is not None:
            self.rgbd_batch.close()
        for product, outputs, _, _ in self.cameras.values():
            if product is None:
                continue
            for annot, _ in outputs.values():
                annot.detach([product])
            product.destroy()
