"""米制建筑场景、相机与基础灯光。"""

import math

from pxr import Gf, Usd, UsdGeom, UsdLux

IMAGE_SIZE = (960, 600)
HFOV = 80.0


def camera_prim(stage, path, pose):
    cam = UsdGeom.Camera.Define(stage, path)
    mat = (
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(*pose["eye"]), Gf.Vec3d(*pose["target"]), Gf.Vec3d(0, 0, 1))
        .GetInverse()
    )
    cam.MakeMatrixXform().Set(mat)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * IMAGE_SIZE[1] / IMAGE_SIZE[0])
    cam.CreateFocalLengthAttr(20.955 / (2 * math.tan(math.radians(HFOV / 2))))
    cam.CreateClippingRangeAttr((0.08, 320.0))
    return cam


def new_scene(file, first):
    stage = Usd.Stage.CreateNew(str(file))
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.SetStageUpAxis(stage, "Z")
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": first}}
    return stage


def add_lights(stage):
    sky = UsdLux.DomeLight.Define(stage, "/World/Lighting/Sky")
    sky.CreateIntensityAttr(420.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Sun")
    sun.AddRotateXYZOp().Set((32.0, -23.0, -31.0))
    sun.CreateIntensityAttr(640.0)
    sun.CreateAngleAttr(12.0)
