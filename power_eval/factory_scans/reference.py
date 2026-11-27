"""按本机采集包开单独的原始对照，不向资产搭建层传递几何、材质或照片。"""

import json

from pxr import UsdGeom

from power_eval.protocol import ROOT, atomic_json

from .geometry import add_lights, camera_prim, new_scene
from .sources import OUTPUT, SITES, inventory


def prepare(key):
    inventory(key)
    out = (OUTPUT / key).resolve()
    views = json.loads((ROOT / "assets/backgrounds/factory_scans/reference_views.json").read_text())[
        key
    ]
    stage = new_scene(out / "reference.usda", "/World/Views/overview")
    scan = UsdGeom.Xform.Define(stage, "/World/OriginalScan")
    scan.GetPrim().GetReferences().AddReference("source/gauss.usda", "/World")
    proxy = stage.GetPrimAtPath("/World/OriginalScan/mesh")
    if proxy:
        UsdGeom.Imageable(proxy).MakeInvisible()
    for name, pose in views.items():
        camera_prim(stage, "/World/Views/" + name, pose)
    add_lights(stage)
    stage.GetRootLayer().Save()
    file = out / "reference_views.json"
    atomic_json(file, {"views": views, "resolution": [960, 600]})


if __name__ == "__main__":
    import sys

    for key in sys.argv[1:] or SITES:
        prepare(key)
