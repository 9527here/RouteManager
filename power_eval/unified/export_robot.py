"""从实际 R4 组合 USD 导出外部客户端使用的 URDF 及相对网格。"""

import sys
from pathlib import Path


def export(source, directory):
    from unittest.mock import patch

    from isaacsim.asset.exporter.urdf.converter import UsdToUrdfConverter, usd_to_urdf
    from pxr import Usd, UsdGeom, UsdPhysics

    directory.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.Open(str(source.resolve(strict=True)))
    converter = UsdToUrdfConverter(
        stage=stage,
        root_prim_path="/World/H012Mobile",
        mesh_dir_name="meshes",
        mesh_path_prefix="./",
    )
    original = usd_to_urdf.read_link

    def read_owned_link(prim, **options):
        link = original(prim, **options)

        def owner(item):
            shape = item.geometry.source_prim
            ancestor = shape
            while ancestor and not ancestor.HasAPI(UsdPhysics.RigidBodyAPI):
                ancestor = ancestor.GetParent()
            return ancestor == prim

        # 6.2 的导出器在遇到子刚体时 continue，仍遍历它的后代。
        # H012 的 link 是嵌套层级，同一形状只能属于最近的刚体。
        link.visuals = [
            e
            for e in link.visuals
            if owner(e)
            and UsdGeom.Imageable(e.geometry.source_prim).ComputeVisibility()
            != UsdGeom.Tokens.invisible
        ]
        link.collisions = [
            e
            for e in link.collisions
            if owner(e)
            and e.geometry.source_prim.HasAPI(UsdPhysics.CollisionAPI)
            and UsdPhysics.CollisionAPI(e.geometry.source_prim)
            .GetCollisionEnabledAttr()
            .Get()
            is not False
        ]
        return link

    with patch.object(usd_to_urdf, "read_link", read_owned_link):
        converter.convert(str(directory / "h012_r4.urdf"))


if __name__ == "__main__":
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "width": 1280,
            "height": 720,
            "extra_args": ["--enable", "isaacsim.asset.exporter.urdf"],
        }
    )
    try:
        export(Path(sys.argv[1]), Path(sys.argv[2]).resolve())
    finally:
        app.close()
