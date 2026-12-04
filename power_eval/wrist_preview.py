"""原生右腕评测预览。单独触发渲染，避免改变策略观测的像素几何。"""

import numpy as np
from scipy.spatial.transform import Rotation

from .camera_optics import configure_camera_resolution as configure_wrist_resolution

WRIST_PREVIEW_SIZE = (1280, 720)


def camera_pose(link_pose, mount):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(link_pose[3:]).as_matrix()
    matrix[:3, 3] = link_pose[:3]
    return matrix @ mount


def configure_wrist_720p(camera):
    """以原安装位姿扩展横向视野，并把针孔标定换算到 720p。"""
    configure_wrist_resolution(camera, WRIST_PREVIEW_SIZE)


class WristPreview:
    def __init__(self, stage, wrist):
        from pxr import Gf, Sdf, UsdGeom

        self.stage = stage
        source = wrist.GetPrim()
        camera = UsdGeom.Camera.Define(stage, str(wrist.GetPath()) + "720p")
        self.path = camera.GetPath()
        prim = camera.GetPrim()
        prim.GetReferences().AddInternalReference(source.GetPath())
        prim.CreateAttribute("omni:sensor:tickRate", Sdf.ValueTypeNames.Float).Set(0.0)
        camera.ClearXformOpOrder()
        self.pose = camera.AddTransformOp(opSuffix="preview")
        self.pose.Set(Gf.Matrix4d(1.0))

        configure_wrist_720p(camera)

    def capture(self, world_from_camera, product, annotator, sim):
        import omni.physx
        import omni.replicator.core as rep
        from pxr import Gf, Usd

        clock = sim.get_simulation_time()
        self.pose.Set(Gf.Matrix4d(world_from_camera.T.tolist()))
        omni.physx.get_physx_interface().update_transformations(False, True, True, False)
        # 复用已有双列 RTX 图集，临时用高清机位替换右侧图块。Kit 保留图集布局，
        # 将相机数临时改成一路仍可能画出两张同样的图。
        texture = product.hydra_texture
        cameras = self.stage.GetPrimAtPath(product.path).GetRelationship("camera")
        original_targets = cameras.GetTargets()
        if len(original_targets) != 2:
            raise RuntimeError("右腕预览需要已有的双视图 RTX 图集")
        original_size = (texture.width, texture.height)
        width, height = WRIST_PREVIEW_SIZE

        def render():
            rep.orchestrator.step(delta_time=0.0, pause_timeline=False, wait_for_render=True)
            if sim.get_simulation_time() != clock:
                raise RuntimeError("右腕预览渲染期间物理时钟发生变化")

        def configure(size, targets):
            # 旧读回缓冲在 RTX 调整尺寸后会释放，先解绑，再按新尺寸挂回标注器。
            if annotator.is_attached:
                annotator.detach([product])
            texture.width, texture.height = size
            with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                cameras.SetTargets(targets)
            render()
            annotator.attach([product])
            for _ in range(3):
                render()

        try:
            configure((2 * width, height), [original_targets[0], self.path])
            for _ in range(16):
                render()
                raw = annotator.get_data()
                pixels = np.asarray(raw["data"] if isinstance(raw, dict) else raw)
                if pixels.ndim == 3 and pixels.shape[:2] == (height, 2 * width):
                    rgb = pixels[:, width:, :3]
                    if rgb.shape[2] == 3 and rgb.dtype == np.uint8 and rgb.std() > 1.0:
                        return np.ascontiguousarray(rgb).copy()
            raise RuntimeError(f"右腕预览没有输出有效的 {width}×{height} RGB：{pixels.shape}")
        finally:
            configure(original_size, original_targets)
