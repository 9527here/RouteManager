"""双柜操作基准的管廊设备。厂区逐场重建在 factory_scans。"""

import json
import shutil
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

from power_eval.protocol import ROOT, atomic_text, digest

SCAN_SITE = ROOT / "third_party/vla_assets/L2_仿真运行/场景/H012_工厂交互场景_20261118"
BAY = "/World/Hall/ProcessBay"
LOOKS = BAY + "/Looks"
SIMREADY_REVISION = "99bb6c7c1247ff3a1f63e484996336e9e35b9cf8"
SIMREADY = (
    "ibcTank_steel_stainless_a01",
    "equipment_airCompressor_a01",
    "barrier_fence_metal_a02",
)

# 固定于厂房的相机，位置不随部署 JSON 中的可动柜位平移。
GALLERY_VIEWS = {
    "gallery": ("Gallery", (6.8, -8.3, 5.0), (-0.85, 0.1, 1.4), 23.0),
    "row": ("SwitchgearAisle", (3.9, 1.30, 1.62), (0.05, 0.83, 1.01), 22.0),
}


def _visual_layer(source, out, *, branches=(), reference_prim=None):
    """取原材质和渲染几何。额外碰撞只在最终场景写一次，背景部件不会注册新机构。"""
    if reference_prim:
        model = Usd.Stage.CreateInMemory()
        root = UsdGeom.Xform.Define(model, "/Model")
        model.SetDefaultPrim(root.GetPrim())
        root.GetPrim().GetReferences().AddReference(str(source), reference_prim)
        root.ClearXformOpOrder()
    elif branches:
        mask = Usd.StagePopulationMask([Sdf.Path(v) for v in branches])
        model = Usd.Stage.OpenMasked(str(source), mask)
    else:
        model = Usd.Stage.Open(str(source))
    with Usd.EditContext(model, model.GetSessionLayer()):
        variants = model.GetDefaultPrim().GetVariantSets()
        for key in ("PhysX", "Newton", "MuJoCo"):
            if "Disabled" in variants.GetVariantSet(key).GetVariantNames():
                variants.SetSelection(key, "Disabled")
        # 这些出厂 USD 将碰撞 API 声明在实例代理上。只展开派生层，源资产不写回。
        while instances := [p for p in model.Traverse() if p.IsInstance()]:
            for p in instances:
                p.SetInstanceable(False)
        for prim in list(model.Traverse()):
            if not prim.IsActive():
                continue
            if (
                prim.IsA(UsdPhysics.Joint)
                or prim.HasAPI(UsdLux.LightAPI)
                or prim.IsA(UsdGeom.Camera)
            ):
                prim.SetActive(False)
                continue
            schemas = prim.GetMetadata("apiSchemas")
            if schemas:
                keep = [
                    a
                    for a in schemas.GetAppliedItems()
                    if not a.startswith(("Physics", "Physx", "Newton", "Mjc"))
                ]
                if len(keep) != len(schemas.GetAppliedItems()):
                    prim.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit(keep))
        flat = model.Flatten(False)
        flat.Export(str(out))


def _bounds(prim):
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), ["default", "render"], False, False
    )
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if box.IsEmpty():
        raise ValueError("资产没有可见几何：" + str(prim.GetPath()))
    return np.array([box.GetMin(), box.GetMax()], dtype=float)


def _pipe_rack(stage, box):
    materials = {}
    for name, color, metallic, roughness in (
        ("Steel", (0.23, 0.29, 0.31), 0.72, 0.34),
        ("Galvanized", (0.61, 0.66, 0.68), 0.87, 0.27),
        ("Green", (0.075, 0.27, 0.19), 0.45, 0.36),
        ("Cream", (0.65, 0.57, 0.36), 0.42, 0.4),
    ):
        mat = UsdShade.Material.Define(stage, LOOKS + "/" + name)
        shader = UsdShade.Shader.Define(stage, str(mat.GetPath()) + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        materials[name] = mat

    def bind(shape, name):
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(materials[name])

    def cylinder(path, center, r, h, axis, material):
        shape = UsdGeom.Cylinder.Define(stage, path)
        shape.CreateRadiusAttr(r)
        shape.CreateHeightAttr(h)
        shape.CreateAxisAttr(axis)
        shape.AddTranslateOp().Set(tuple(center))
        bind(shape, material)

    portal_y = (-6.2, -2.2, 1.8, 5.8)
    lines = (
        (-3.85, 0.145, "Galvanized"),
        (-3.16, 0.103, "Green"),
        (-2.54, 0.083, "Cream"),
    )
    for i, y in enumerate(portal_y):
        path = BAY + f"/PipeRack/Portal{i}"
        for j, x in enumerate((-4.33, -1.99)):
            post = path + f"/Pier{j}"
            shoe = box(
                stage,
                post + "/Foot",
                (x - 0.175, y - 0.175, 0),
                (x + 0.175, y + 0.175, 0.036),
                collision=True,
            )
            bind(shoe, "Steel")
            for n, xx in enumerate((x - 0.074, x + 0.074)):
                bind(
                    box(
                        stage,
                        post + f"/Flange{n}",
                        (xx - 0.009, y - 0.073, 0.036),
                        (xx + 0.009, y + 0.073, 3.12),
                    ),
                    "Steel",
                )
            bind(
                box(
                    stage,
                    post + "/Web",
                    (x - 0.069, y - 0.008, 0.036),
                    (x + 0.069, y + 0.008, 3.12),
                ),
                "Steel",
            )
            box(
                stage,
                post + "/Envelope",
                (x - 0.083, y - 0.073, 0.036),
                (x + 0.083, y + 0.073, 3.12),
                collision=True,
                hidden=True,
            )
            for n, (ax, ay) in enumerate(
                ((-0.125, -0.125), (-0.125, 0.125), (0.125, -0.125), (0.125, 0.125))
            ):
                cylinder(
                    post + f"/Anchor{n}",
                    (x + ax, y + ay, 0.046),
                    0.018,
                    0.020,
                    "Z",
                    "Galvanized",
                )
        for j, z in enumerate((3.12, 3.29)):
            bind(
                box(
                    stage,
                    path + f"/BeamFlange{j}",
                    (-4.49, y - 0.09, z),
                    (-1.83, y + 0.09, z + 0.021),
                ),
                "Steel",
            )
        bind(
            box(
                stage,
                path + "/BeamWeb",
                (-4.49, y - 0.01, 3.14),
                (-1.83, y + 0.01, 3.29),
            ),
            "Steel",
        )
        for j, (x, r, _) in enumerate(lines):
            bind(
                box(
                    stage,
                    path + f"/Saddle{j}",
                    (x - r * 0.7, y - 0.095, 3.311),
                    (x + r * 0.7, y + 0.095, 3.358),
                ),
                "Steel",
            )

    def tube(name, points, radius, finish):
        rings = np.array(points, dtype=float)
        tangent = np.diff(rings, axis=0)
        tangent /= np.linalg.norm(tangent, axis=1)[:, None]
        mid = np.vstack((tangent[0], tangent[1:] + tangent[:-1], tangent[-1]))
        mid /= np.linalg.norm(mid, axis=1)[:, None]
        points = []
        u = np.array([1.0, 0.0, 0.0])
        angle = np.arange(24) * 2 * np.pi / 24
        for center, t in zip(rings, mid, strict=True):
            u -= np.dot(u, t) * t
            u /= np.linalg.norm(u)
            v = np.cross(t, u)
            points.extend(
                center
                + radius * (np.outer(np.cos(angle), u) + np.outer(np.sin(angle), v))
            )
        mesh = UsdGeom.Mesh.Define(stage, name)
        mesh.CreatePointsAttr(np.array(points).tolist())
        faces = [
            [
                j * 24 + k,
                j * 24 + (k + 1) % 24,
                (j + 1) * 24 + (k + 1) % 24,
                (j + 1) * 24 + k,
            ]
            for j in range(len(rings) - 1)
            for k in range(24)
        ]
        mesh.CreateFaceVertexIndicesAttr(np.asarray(faces).ravel().tolist())
        mesh.CreateFaceVertexCountsAttr([4] * len(faces))
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDoubleSidedAttr(True)
        bind(mesh, finish)

    # 三根管从地坪套管起落。两端弯头与直管共用网格，管底接触四榀横梁上的管托。
    for i, (x, r, finish) in enumerate(lines):
        base = BAY + f"/PipeRack/Main{i}"
        h, bend = 3.358 + r, 0.35
        y0, y1 = -7.06 - i * 0.13, 6.57 + i * 0.13
        path = [(x, y0, 0.06), (x, y0, h - bend)]
        for a in np.linspace(0, np.pi / 2, 13)[1:]:
            path.append((x, y0 + bend * (1 - np.cos(a)), h - bend + bend * np.sin(a)))
        path.append((x, y1 - bend, h))
        for a in np.linspace(0, np.pi / 2, 13)[1:]:
            path.append((x, y1 - bend + bend * np.sin(a), h - bend + bend * np.cos(a)))
        path.append((x, y1, 0.06))
        tube(base + "/Tube", path, r, finish)
        for j, y in enumerate((y0, y1)):
            cylinder(
                base + f"/FloorFlange{j}", (x, y, 0.045), r * 1.52, 0.09, "Z", "Steel"
            )
            box(
                stage,
                base + f"/RiserEnvelope{j}",
                (x - r, y - r, 0),
                (x + r, y + r, h - bend),
                collision=True,
                hidden=True,
            )
        for j, y in enumerate(portal_y):
            cylinder(base + f"/Band{j}", (x, y, h), r + 0.008, 0.055, "Y", "Galvanized")

    # 从本机泵撬实际集管的南端接至回水管；弯头连续，不把贴在一起的端盖当成接管。
    port = stage.GetPrimAtPath(
        BAY + "/CirculationPump/Model/ServiceBay/ProtectedEquipment/ServiceHeader"
    )
    lo, hi = _bounds(port)
    x, z = (lo[0] + hi[0]) * 0.5, (lo[2] + hi[2]) * 0.5
    r = (hi[2] - lo[2]) * 0.5
    y = lo[1] - 0.42
    bend = 0.16
    top = 3.358 + lines[1][1]
    path = [(x, lo[1] + 0.002, z), (x, y + bend, z)]
    for a in np.linspace(0, np.pi / 2, 12)[1:]:
        path.append((x, y + bend - bend * np.sin(a), z + bend - bend * np.cos(a)))
    path.append((x, y, top - bend))
    for a in np.linspace(0, np.pi / 2, 12)[1:]:
        path.append((x - bend + bend * np.cos(a), y, top - bend + bend * np.sin(a)))
    path.append((lines[1][0], y, top))
    tube(BAY + "/PipeRack/PumpReturn", path, r, "Green")
    cylinder(
        BAY + "/PipeRack/ReturnCoupling",
        (x, lo[1], z),
        r * 1.5,
        0.04,
        "Y",
        "Galvanized",
    )


def build_process_bay(stage, out, box, part, sign):
    out = Path(out)
    layers = out / "process_assets"
    layers.mkdir(exist_ok=True)
    shutil.copyfile(
        ROOT / "assets/backgrounds/NVIDIA-SimReady-LICENSE.txt",
        layers / "NVIDIA-SimReady-LICENSE.txt",
    )
    sources, installed = {}, {}

    def place(name, source, xy, yaw, *, center=True):
        xf = UsdGeom.Xform.Define(stage, BAY + "/" + name)
        model = stage.DefinePrim(str(xf.GetPath()) + "/Model", "Xform")
        file = (
            str(source.relative_to(out)) if source.is_relative_to(out) else str(source)
        )
        model.GetReferences().AddReference(file)
        model.SetInstanceable(True)
        translate = xf.AddTranslateOp()
        xf.AddRotateZOp().Set(yaw)
        bounds = _bounds(model)
        offset = np.mean(bounds[:, :2], axis=0) if center else np.zeros(2)
        xyz = [*(np.asarray(xy) - offset), 0.0 - bounds[0, 2]]
        translate.Set(Gf.Vec3d(*xyz))
        lo, hi = bounds + xyz
        box(
            stage, str(xf.GetPath()) + "_Collision", lo, hi, collision=True, hidden=True
        )
        installed[name] = {
            "asset": source.name,
            "yaw_deg": yaw,
            "bounds_m": [lo.tolist(), hi.tolist()],
        }

    # 前两处源工位只提取阀管、泵组和各自材质，不引入另一台机器人或整场高斯。
    for title, pattern, branch, file_name, xy, yaw in (
        (
            "BranchValve",
            "01_*",
            "/World/ProcessLine",
            "branch_valve",
            (-1.13, -2.50),
            0,
        ),
        (
            "CirculationPump",
            "02_*",
            "/World/ServiceBay/ProtectedEquipment",
            "pump_skid",
            (-3.10, 3.76),
            90,
        ),
    ):
        source = next(SCAN_SITE.glob(pattern)).resolve()
        file = layers / (file_name + ".usdc")
        _visual_layer(source, file, branches=(branch, "/World/Materials"))
        sources[title] = {
            "source": str(source),
            "prim": branch,
            "sha256": digest(source),
        }
        place(title, file, xy, yaw)
    cache = ROOT / "outputs/simready_asset_cache" / SIMREADY_REVISION
    models = {}
    for name in SIMREADY:
        package = cache / name / "simready_usd"
        if not (cache / name / ".usd-entry").is_file():
            from huggingface_hub import snapshot_download

            snapshot_download(
                "nvidia/simready-assets",
                repo_type="dataset",
                revision=SIMREADY_REVISION,
                allow_patterns=[
                    f"{name}/simready_usd/**",
                    f"{name}/.metadata/LICENSE.txt",
                ],
                ignore_patterns=["**/.thumbs/**"],
                local_dir=cache,
                token=False,
            )
        files = [
            p for p in package.glob("sm_*") if p.suffix in (".usd", ".usda", ".usdc")
        ]
        if len(files) != 1:
            raise ValueError(f"SimReady 包 {name} 的入口文件数为 {len(files)}")
        source = files[0].resolve()
        marker = cache / name / ".usd-entry"
        if not marker.is_file():
            atomic_text(marker, files[0].relative_to(cache).as_posix())
        file = layers / (name + ".usdc")
        _visual_layer(source, file)
        models[name] = file
        sources[name] = {
            "source": str(source),
            "sha256": digest(source),
            "license": "CC BY 4.0",
            "publisher": "NVIDIA",
            "url": f"https://huggingface.co/datasets/nvidia/simready-assets/tree/{SIMREADY_REVISION}/{name}",
            "use": "保留原尺寸和外观，移除动态机构并单独设置导航碰撞。",
        }
    tank, compressor, rail = [models[n] for n in SIMREADY]
    for i, y in enumerate((-4.49, -2.68)):
        place(f"StainlessTank{i}", tank, (-3.08, y), 90)
    place("AirCompressor", compressor, (-2.98, 0.21), 90)
    for i, (x, y, angle) in enumerate(
        (
            (-1.47, -5.35, 90),
            (-1.47, -4.02, 90),
            (-1.47, 2.75, 90),
            (-1.47, 4.10, 90),
            (-3.20, 5.12, 0),
        )
    ):
        place(f"MachineGuard{i}", rail, (x, y), angle)
    _pipe_rack(stage, box)
    # 墙上的接线盒、保护管和灭火器挂在真正的西侧围护墙，门口的消防通道留空。
    part("ProcessBay/WallFuse", "SM_FuseBox_04.usd", (-5.82, -0.8, 1.10))
    part("ProcessBay/WallConduit", "SM_WallWire_06.usd", (-5.87, -1.04, 1.40))
    part("ProcessBay/FirePoint", "SM_FireExtinguisher_02.usd", (-5.76, -5.10, 0.44))
    sign(
        stage,
        out,
        "Electrical",
        "配电检修区",
        "E–01   /   ELECTRICAL",
        (-5.897, 0.1, 2.32),
        1.20,
        0.30,
    )
    return {
        "layout_note": "双柜操作基准。动力柜位于已验操作点，GGD-D3 的位置暂定。",
        "assets": sources,
        "placements": installed,
        "static_layer_sha256": {
            f.name: digest(f) for f in sorted(layers.glob("*.usdc"))
        },
    }


def measure_process_bay(stage):
    """由已组合的可见模型和碰撞 USD 复算通道与接地，新建场景和交付复核共用。"""
    if stage.GetPrimAtPath("/World/Hall/Electrical/Partition"):
        raise ValueError("新工位中仍存在旧屏墙")
    if stage.GetPrimAtPath(BAY + "/Switchgear"):
        raise ValueError("双柜工位仍含旧的柜列")
    models = {}
    for key,path in (("power","/World/PowerCabinet"),("d3","/World/D3")):
        prim=stage.GetPrimAtPath(path)
        if not prim:
            raise ValueError("双柜工位缺少 "+path)
        joints=[p for p in Usd.PrimRange(prim) if p.IsA(UsdPhysics.Joint)]
        models[key]={"prim":path,"joint_count":len(joints)}
    if models["power"]["joint_count"]!=11 or models["d3"]["joint_count"]!=25:
        raise ValueError("两台柜体的机构数与指定版本不符")
    return {"cabinet_count_including_target":2,"models":models,"temporary_d3":True}
