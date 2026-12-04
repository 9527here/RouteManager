"""只在策略需要图像时建立 RTX 产品，背景只参与成像。"""
import json
from pathlib import Path

import numpy as np

from .protocol import digest
from .wrist_preview import WristPreview, camera_pose


def front_matrix(center):
    from pxr import Gf
    eye = Gf.Vec3d(*(center + [-.40, -.26, .14]))
    return Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(*center), Gf.Vec3d(0,0,1)).GetInverse()


def apply_background(stage, spec, center):
    from pxr import Gf, Sdf, UsdGeom, UsdShade
    mode, path = spec
    if mode == "3d":
        from scripts.factory_backgrounds import attach
        plan = json.loads(Path(path).read_text())
        info = attach(stage, plan)
        # 缓存只包含原采集视野内的设备。用两个真实机位对齐水平视线，保持车间地面水平。
        asset = UsdGeom.Xformable(stage.GetPrimAtPath(info["namespace"]))
        src = np.asarray(plan["camera"]["world_matrix"])
        dst = np.asarray(front_matrix(center))
        yaw = np.arctan2(-dst[2,1],-dst[2,0]) - np.arctan2(-src[2,1],-src[2,0])
        c,s = np.cos(yaw),np.sin(yaw)
        trans = np.eye(4)
        trans[:3,:3] = [[c,-s,0],[s,c,0],[0,0,1]]
        trans[:3,3] = dst[3,:3] - trans[:3,:3] @ src[3,:3]
        asset.AddTransformOp(opSuffix="benchCamera").Set(Gf.Matrix4d(trans.T.tolist()))
        return {"mode":mode,"plan":str(path),"sha256":info["scene_sha256"],"world_from_factory":trans.tolist()}
    if mode != "photos":
        raise ValueError("背景类型无效")
    from .photos import FACES
    hashes = {}
    for name, axes in FACES.items():
        candidates = [p for p in Path(path).iterdir()
                      if p.stem == name and p.suffix.lower() in (".png", ".jpg", ".jpeg")]
        if len(candidates) != 1:
            raise ValueError(f"六面图片目录需要唯一的 {name}.png 或 JPG")
        image = candidates[0].resolve()
        hashes[name] = digest(image)
        n, u, v = np.asarray(axes)
        uv = [(0,0), (1,0), (1,1), (0,1)]
        mesh = UsdGeom.Mesh.Define(stage, f"/World/Photos/{name}")
        points = [8. * (n + (2*s-1)*u + (2*t-1)*v) for s, t in uv]
        mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
        mesh.CreateFaceVertexCountsAttr([4])
        # 相机在立方体内部，表面着色法向和发光面都朝内。
        mesh.CreateFaceVertexIndicesAttr([3,2,1,0])
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.GetPrim().CreateAttribute("primvars:doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
        mesh.GetPrim().CreateAttribute("primvars:invisibleToSecondaryRays", Sdf.ValueTypeNames.Bool).Set(True)
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, "vertex").Set(uv)
        material = UsdShade.Material.Define(stage, f"/World/Photos/Materials/{name}")
        def shader(child, shader_id):
            s = UsdShade.Shader.Define(stage, material.GetPath().AppendChild(child))
            s.CreateIdAttr(shader_id)
            return s
        st = shader("UV", "UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        texture = shader("Photo", "UsdUVTexture")
        texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(image))
        texture.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
        surface = shader("Surface", "UsdPreviewSurface")
        color = texture.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(color)
        surface.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(color)
        material.CreateSurfaceOutput().ConnectToSource(surface.CreateOutput("surface", Sdf.ValueTypeNames.Token))
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return {"mode": mode, "faces": hashes}


class CameraRig:
    def __init__(self, stage, root, center):
        import omni.replicator.core as rep
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        front = UsdGeom.Camera.Define(stage, "/World/Front")
        front.AddTransformOp().Set(front_matrix(center))
        front.CreateHorizontalApertureAttr(24.)
        front.CreateFocalLengthAttr(22.)
        front.CreateClippingRangeAttr(Gf.Vec2f(.01, 50.))
        source = next(p for p in Usd.PrimRange(root) if p.IsA(UsdGeom.Camera))
        link = source.GetParent()
        while link and not link.HasAPI(UsdPhysics.RigidBodyAPI):
            link = link.GetParent()
        self.link = link.GetName()
        cache = UsdGeom.XformCache()
        self.mount = np.asarray(cache.GetLocalToWorldTransform(source)*cache.GetLocalToWorldTransform(link).GetInverse()).T
        wrist = UsdGeom.Camera.Define(stage, "/World/WristView")
        wrist.GetPrim().GetReferences().AddInternalReference(source.GetPath())
        wrist.ClearXformOpOrder()
        self.pose_op = wrist.AddTransformOp(opSuffix="measured")
        self.pose_op.Set(Gf.Matrix4d(1.))
        # 双视图共用一次渲染更新，避免只有第一个独立产品获得帧。
        rep.orchestrator.set_capture_on_play(False)
        self.product = rep.create.render_product_tiled(cameras=[str(front.GetPath()),str(wrist.GetPath())],
                                                        tile_resolution=(640,480),name="PowerEvalRGB")
        self.annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        self.annotator.attach([self.product])
        self.preview = WristPreview(stage, wrist)

    def wrist_pose(self, arm):
        index = list(arm.shared_metatype.link_names).index(self.link)
        return camera_pose(arm.get_link_transforms()[0, index], self.mount)

    def capture_wrist(self, arm, sim):
        return self.preview.capture(self.wrist_pose(arm), self.product, self.annotator, sim)

    def capture(self, arm):
        import omni.physx
        import omni.replicator.core as rep
        from pxr import Gf
        self.pose_op.Set(Gf.Matrix4d(self.wrist_pose(arm).T.tolist()))
        omni.physx.get_physx_interface().update_transformations(False, True, True, False)
        for _ in range(48):
            rep.orchestrator.step(delta_time=0., pause_timeline=False)
            raw = self.annotator.get_data()
            frame = np.asarray(raw["data"] if isinstance(raw,dict) else raw)
            if frame.ndim == 3 and frame.shape[:2] == (480,1280):
                images = {key:frame[:,i*640:(i+1)*640,:3].copy() for i,key in enumerate(("front","wrist"))}
                if all(im.max()>0 for im in images.values()):
                    return images
        raise RuntimeError(f"RTX 未输出有效的双路 640×480 RGB，平铺缓冲形状 {frame.shape}")

    def close(self):
        self.annotator.detach([self.product])
        self.product.destroy()
