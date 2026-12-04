"""从整机原有胸部和右腕光学模型取图，使用相应刚体的当步 PhysX 位姿。"""
import numpy as np

from .wrist_preview import WristPreview, camera_pose


class RobotCameras:
    def __init__(self, stage, root):
        import omni.replicator.core as rep
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

        self.views, self.calibration = {}, {}
        cameras = {p.GetName():p for p in Usd.PrimRange(root) if p.IsA(UsdGeom.Camera)}
        cache = UsdGeom.XformCache()
        paths = []
        by_role = {p.GetAttribute("routeManager:role").Get(): p for p in cameras.values()
                   if p.HasAttribute("routeManager:role")}
        # 换装时设备角色稳定，历史资产仍可按原来的相机名读取。
        for role, device_role, legacy_name in (("chest", "chest_camera", "chest_gemini_335l_rgb_camera"),
                                                ("wrist", "right_hand_camera", "right_wrist_d435_rgb_camera")):
            src = by_role.get(device_role) or cameras[legacy_name]
            link = src.GetParent()
            while not link.HasAPI(UsdPhysics.RigidBodyAPI):
                link = link.GetParent()
            mount = np.asarray(cache.GetLocalToWorldTransform(src)*cache.GetLocalToWorldTransform(link).GetInverse()).T
            camera = UsdGeom.Camera.Define(stage, "/World/EvaluationCameras/"+role)
            camera.GetPrim().GetReferences().AddInternalReference(src.GetPath())
            # 交付相机的 ROS 发布频率与暂停时间线下的逐帧采集独立。
            camera.GetPrim().CreateAttribute("omni:sensor:tickRate",Sdf.ValueTypeNames.Float).Set(0.)
            camera.ClearXformOpOrder()
            op = camera.AddTransformOp(opSuffix="feedback")
            op.Set(Gf.Matrix4d(1.))
            self.views[role] = (link.GetName(),mount,op)
            paths.append(str(camera.GetPath()))
            k = src.GetAttribute("routeManager:cameraInfoK").Get()
            d = src.GetAttribute("routeManager:cameraInfoD").Get()
            if k is None:
                def lens(key):
                    return src.GetAttribute("omni:lensdistortion:opencvPinhole:"+key).Get()
                fx,fy,cx,cy = [lens(key) for key in ("fx","fy","cx","cy")]
                if all(value is not None for value in (fx,fy,cx,cy)):
                    k = [[fx,0,cx],[0,fy,cy],[0,0,1]]
                    d = [lens(key) for key in ("k1","k2","p1","p2","k3","k4","k5","k6")]
            self.calibration[role] = dict(status="known" if k is not None else "unknown",
                intrinsics=np.asarray(k).reshape(3,3).tolist() if k is not None else None,
                distortion=list(d) if d is not None else None,
                camera_frame=str(src.GetPath()),parent_frame=str(link.GetPath()),
                parent_T_camera=mount.tolist(),axes="USD camera, optical direction -Z, up +Y",
                source="H012 USD camera mount and lens")
            if role == "wrist":
                self.preview = WristPreview(stage, camera)
        rep.orchestrator.set_capture_on_play(False)
        self.product = rep.create.render_product_tiled(cameras=paths,tile_resolution=(640,480),name="D3RobotRGB")
        self.annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        self.annotator.attach([self.product])

    def capture_wrist(self, w):
        link, mount, _ = self.views["wrist"]
        pose = w.arm.get_link_transforms()[0, w.links[link]]
        return self.preview.capture(camera_pose(pose, mount), self.product, self.annotator, w.sim)

    def capture(self,w):
        import omni.physx
        import omni.replicator.core as rep
        from pxr import Gf

        positions = w.arm.get_link_transforms()[0]
        for name,mount,op in self.views.values():
            op.Set(Gf.Matrix4d(camera_pose(positions[w.links[name]], mount).T.tolist()))
        step = w.sim.get_simulation_time()
        omni.physx.get_physx_interface().update_transformations(False,True,True,False)
        last_shape, deviations = None, {}
        for _ in range(48):
            rep.orchestrator.step(delta_time=0.,pause_timeline=False)
            frame = self.annotator.get_data()
            frame = np.asarray(frame['data'] if isinstance(frame,dict) else frame)
            last_shape = frame.shape
            if w.sim.get_simulation_time() != step:
                raise RuntimeError("拍照期间物理时钟发生变化")
            if frame.shape[:2] == (480,1280):
                images = {s:frame[:,i*640:(i+1)*640,:3].copy() for i,s in enumerate(self.views)}
                deviations = {s:float(im.std()) for s,im in images.items()}
                if all(im.dtype==np.uint8 and im.std()>1. for im in images.values()):
                    return images
        raise RuntimeError(f"胸部或右腕相机没有输出有效的 640×480 RGB：缓冲 {last_shape}，图像标准差 {deviations}")

    def close(self):
        self.annotator.detach([self.product])
        self.product.destroy()
