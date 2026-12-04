"""用本机已有的 NVIDIA 厂房模块、H012 和封存的可动柜体组合可编辑工厂。"""

import json
import os
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

from power_eval.protocol import PHYSICS_HZ, ROOT, atomic_json, digest
from scripts.nvidia_factory_assets import module_matrix, resolve_layout

from power_eval.factory_scans.sources import D3

from .conveyor import measure_roller_line, roller_line
from .process_bay import GALLERY_VIEWS, build_process_bay, measure_process_bay

OUTPUT = ROOT / "outputs/factory_nav_power"
CABINET = ROOT / "third_party/vla_assets/L2_仿真运行/场景/H012_工厂交互场景_20261118/assets/动力柜.usda"
# 此工位的已验按压轨迹用 R4 的负升降值，重建旧场景时固定其对应模型。
ROBOT = ROOT / "third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/H012_Full_Right_Gemini305g_20261125_R4/humanoid_robot.usd"
PARTS = ROOT / "outputs/view_randomization/nvidia_factories/assets/manifest.json"
PANEL_REV = "99bb6c7c1247ff3a1f63e484996336e9e35b9cf8"
PANEL = (
    ROOT
    / "outputs/simready_asset_cache"
    / PANEL_REV
    / "warehouse_EF_electricPanel_a01"
    / "simready_usd/sm_warehouse_EF_electricPanel_a01_01.usda"
)
ROBOT_PRIM = "/World/Carrier/H012Mobile"
CABINET_PRIM = "/World/PowerCabinet"
FLOOR = "/World/Hall/Slab"
HALL = "/World/Hall"
MAP_BOUNDS = (-6.0, -12.0, 30.0, 12.0)
SPAWN = (18.925, -0.025, 180.0)
GOALS = {
    "cabinet": ("动力柜操作位", (1.125, -0.025, 180.0)),
    "approach": ("配电区入口", (3.925, -0.025, 180.0)),
    "inspection": ("输送线巡检位", (13.94, -3.37, 180.0)),
    "receiving": ("收货区停车位", SPAWN),
}


def translate_box(stage, path, lo, hi, color=None, collision=False, hidden=False):
    lo, hi = np.asarray(lo), np.asarray(hi)
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*((lo + hi) / 2)))
    cube.AddScaleOp().Set(Gf.Vec3f(*(hi - lo)))
    if color:
        cube.CreateDisplayColorAttr([color])
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    if hidden:
        cube.MakeInvisible()
    return cube


def camera(stage, name, eye, target, lens):
    cam = UsdGeom.Camera.Define(stage, "/World/Cameras/" + name)
    cam.AddTransformOp().Set(
        Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
    )
    cam.CreateFocalLengthAttr(lens)
    cam.CreateClippingRangeAttr((0.03, 150.0))


def set_sign_faces(mesh, corners):
    """两面各自从观看者左下角开始贴图；有实际厚度，背面也读正字。"""
    points = np.asarray(corners, dtype=np.float32).astype(float)
    normal = np.cross(points[1]-points[0], points[3]-points[0])
    normal /= np.linalg.norm(normal)
    offset = 0.002 * normal
    front = points + offset
    back = points[[1,0,3,2]] - offset
    mesh.CreatePointsAttr(np.vstack((front,back)).tolist())
    mesh.CreateFaceVertexCountsAttr([4,4])
    mesh.CreateFaceVertexIndicesAttr(list(range(8)))
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(False)
    uv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, "vertex")
    uv.Set(Vt.Vec2fArray([(0,0),(1,0),(1,1),(0,1)] * 2))


def sign(stage, out, name, title, subtitle, origin, width, height, parent=HALL, background="#1c3b45"):
    """原始文字纹理在两侧印刷面分别绑定相同阅读方向。"""
    path = parent + "/Signs/" + name
    texture = out / "signs" / (name + ".png")
    texture.parent.mkdir(exist_ok=True)
    surface = Image.new("RGB", (960, 240), background)
    draw = ImageDraw.Draw(surface)
    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc"
    draw.rectangle((0, 0, 16, 240), fill="#db9250")
    draw.text((43, 14), subtitle, font=ImageFont.truetype(font, 37), fill="#ede0c6")
    draw.text((40, 58), title, font=ImageFont.truetype(font, 100), fill="#fff7ed")
    surface.save(texture)
    mat = UsdShade.Material.Define(stage, path + "/Material")
    shader = UsdShade.Shader.Define(stage, path + "/Material/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    uv = UsdShade.Shader.Define(stage, path + "/Material/UV")
    uv.CreateIdAttr("UsdPrimvarReader_float2")
    uv.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tex = UsdShade.Shader.Define(stage, path + "/Material/Face")
    tex.CreateIdAttr("UsdUVTexture")
    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("signs/" + texture.name))
    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), "result")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        tex.ConnectableAPI(), "rgb"
    )
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    x, y, z = origin
    mesh = UsdGeom.Mesh.Define(stage, path + "/Board")
    set_sign_faces(mesh,
        [
            (x, y - width / 2, z - height / 2),
            (x, y + width / 2, z - height / 2),
            (x, y + width / 2, z + height / 2),
            (x, y - width / 2, z + height / 2),
        ]
    )
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)


def hall_roof(stage):
    """连续双坡屋盖，采光带与两侧檩条共用相同的屋面坡度。"""
    roof = HALL + "/Shell/Roof"
    metal = (0.52, 0.56, 0.56)
    framing = (0.23, 0.29, 0.31)
    pitch = 0.065

    def height(y):
        return 9.05 + (12 - abs(y)) * pitch

    for i, y in enumerate((-12, 12)):
        translate_box(stage, roof + f"/Eave{i}", (-6, y - 0.075, 6.20), (30, y + 0.075, 9.05), metal)
    for i, x in enumerate((-6, 30)):
        gable = UsdGeom.Mesh.Define(stage, roof + f"/Gable{i}")
        gable.CreatePointsAttr(
            [(x, -12, 6.20), (x, 12, 6.20), (x, 12, 9.05), (x, 0, height(0)), (x, -12, 9.05)]
        )
        gable.CreateFaceVertexCountsAttr([5])
        gable.CreateFaceVertexIndicesAttr([0, 1, 2, 3, 4])
        gable.CreateDoubleSidedAttr(True)
        gable.CreateSubdivisionSchemeAttr("none")
        gable.CreateDisplayColorAttr([metal])
    for i, (ya, yb) in enumerate(((-12, -7), (-7, -5.8), (-5.8, 0), (0, 5.8), (5.8, 7), (7, 12))):
        skylight = i in (1, 4)
        material = UsdShade.Material.Define(stage, roof + ("/Daylight" if skylight else "/SheetMetal"))
        shader = UsdShade.Shader.Define(stage, str(material.GetPath()) + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
            (0.70, 0.81, 0.82) if skylight else (0.53, 0.57, 0.58)
        )
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.05 if skylight else 0.44)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.52)
        if skylight:
            shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set((1.7, 1.85, 1.90))
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        # 钢板压筋顺坡排水。采光板也是独立几何，正常视口与机器人相机都能看到屋顶。
        xs = np.linspace(-6.14, 30.14, 289)
        ribs = (0.026, 0.026, 0.0, 0.0)
        points = [(float(x), y, height(y) + ribs[j % 4]) for j, x in enumerate(xs) for y in (ya, yb)]
        shape = UsdGeom.Mesh.Define(stage, roof + f"/Sheet{i}")
        shape.CreatePointsAttr(points)
        shape.CreateFaceVertexCountsAttr([4] * (len(xs) - 1))
        shape.CreateFaceVertexIndicesAttr(
            [k for j in range(len(xs) - 1) for k in (2 * j, 2 * j + 2, 2 * j + 3, 2 * j + 1)]
        )
        shape.CreateDoubleSidedAttr(True)
        shape.CreateSubdivisionSchemeAttr("none")
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(material)
    for j, y in enumerate(np.arange(-11.85, 12, 1.49)):
        z = height(y)
        translate_box(
            stage, roof + f"/Purlin{j}", (-6.00, y - 0.045, z - 0.105), (30.0, y + 0.045, z), framing
        )
    for i, x in enumerate((-5.55, 3, 12, 21, 29.55)):
        for j, y in enumerate((-6.0, 6.0)):
            z = height(y) - 0.17
            rafter = UsdGeom.Cube.Define(stage, roof + f"/Rafter{i}_{j}")
            rafter.CreateSizeAttr(1)
            rafter.AddTranslateOp().Set((x, y, z))
            rafter.AddRotateXOp().Set(float(np.degrees(np.arctan(pitch))) * (1 if y < 0 else -1))
            rafter.AddScaleOp().Set((0.18, 12.031, 0.18))
            rafter.CreateDisplayColorAttr([framing])
            # 下弦架接到屋顶横梁，灯桥不会悬在半空。
            for k, offset in enumerate((-3, 3)):
                sy = y + offset
                translate_box(
                    stage,
                    roof + f"/Hanger{i}_{j}_{k}",
                    (x - 0.035, sy - 0.035, 7.14),
                    (x + 0.035, sy + 0.035, height(sy) - 0.20),
                    framing,
                )
    for i, x in enumerate((-3.0, 6.0, 15.0, 24.0)):
        for j, y in enumerate((-6.4, 6.4)):
            fill = UsdLux.RectLight.Define(stage, roof + f"/SkylightFill{i}_{j}")
            fill.AddTranslateOp().Set((x, y, height(y) - 0.12))
            fill.CreateWidthAttr(6.4)
            fill.CreateHeightAttr(1.0)
            fill.CreateColorAttr((0.92, 0.96, 1.0))
            fill.CreateIntensityAttr(10000.0)


def build(out, robot=ROBOT, cabinet=CABINET):
    from pxr import PhysxSchema

    out = out.resolve()
    robot, cabinet = robot.resolve(strict=True), cabinet.resolve(strict=True)
    parts = json.loads(PARTS.read_text())["parts"]
    file = out / "factory.usda"
    stage = Usd.Stage.CreateNew(str(file))
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetTimeCodesPerSecond(60.0)
    stage.SetEndTimeCode(216000.0)
    used = {}

    def part(path, key, xyz, yaw=0.0, collision=False):
        source = parts[key]
        if key not in used:
            if digest(source["path"]) != source["sha256"]:
                raise ValueError("厂房模块缓存不符：" + key)
            used[key] = {k: source[k] for k in ("source_url", "source_sha256", "sha256")}
        path = HALL + "/" + path
        xf = UsdGeom.Xform.Define(stage, path)
        matrix, lo, hi = module_matrix({"position": xyz, "yaw_deg": yaw}, source["bounds"])
        xf.AddTransformOp().Set(Gf.Matrix4d(*matrix.ravel().tolist()))
        art = stage.DefinePrim(path + "/Model", "Xform")
        art.GetReferences().AddReference(
            os.path.relpath(Path(source["path"]).resolve(), out), source["root"]
        )
        art.SetInstanceable(True)
        if collision:
            # 静态车辆不能驶入设备内部，碰撞和地图共用这个完整设备占地。
            translate_box(stage, path + "_Collision", lo, hi, collision=True, hidden=True)
        return lo, hi

    translate_box(stage, FLOOR, (-6, -12, -0.13), (30, 12, 0), (0.24, 0.27, 0.28), True)
    for i, x in enumerate(range(-3, 30, 6)):
        for j, y in enumerate(range(-9, 12, 6)):
            part(f"FloorTiles/Tile_{i}_{j}", "SM_floor02.usd", (x, y, 0.001))
    # 飞华、嘉利合的设备间有高侧窗。西端四跨直接给窗框留洞，地坪外围保持封闭。
    glass = UsdShade.Material.Define(stage, HALL + "/Shell/WindowGlass")
    shader = UsdShade.Shader.Define(stage, str(glass.GetPath()) + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set((.54,.66,.68))
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set((.36,.47,.51))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.24)
    glass.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    for end, x in enumerate((-6, 30)):
        for j, y in enumerate((-9, -3, 3, 9)):
            for level in range(2):
                if end == 0 and level == 1:
                    frame = HALL + f"/Shell/WestWindow{j}"
                    trim = (.18,.24,.26)
                    pane = translate_box(stage, frame+"/FrostedGlass", (x-.07,y-3,3.10), (x-.04,y+3,6.20))
                    UsdShade.MaterialBindingAPI.Apply(pane.GetPrim()).Bind(glass)
                    for m,offset in enumerate(np.linspace(-2.96,2.96,6)):
                        translate_box(stage,frame+f"/Mullion{m}",(x-.06,y+offset-.029,3.10),(x+.046,y+offset+.029,6.20),trim)
                    for m,z in enumerate((3.10,4.19,5.25,6.15)):
                        translate_box(stage,frame+f"/Rail{m}",(x-.06,y-3,z),(x+.048,y+3,z+.05),trim)
                    continue
                part(f"Shell/End_{end}_{j}_{level}", "SM_WallA_6M.usd", (x, y, 3.10 * level), 180 * end)
    for side, y in enumerate((-12, 12)):
        for j, x in enumerate(range(-3, 30, 6)):
            for level in range(2):
                part(
                    f"Shell/Side_{side}_{j}_{level}",
                    "SM_WallA_6M.usd",
                    (x, y, 3.10 * level),
                    90 + 180 * side,
                )
    for n, (lo, hi) in enumerate(
        [
            ((-6.11, -12.1, 0), (-5.89, 12.1, 6.2)),
            ((29.89, -12.1, 0), (30.11, 12.1, 6.2)),
            ((-6, -12.11, 0), (30, -11.89, 6.2)),
            ((-6, 11.89, 0), (30, 12.11, 6.2)),
        ]
    ):
        translate_box(stage, HALL + f"/Shell/Collider{n}", lo, hi, collision=True, hidden=True)
    for i, x in enumerate((-5.55, 3, 12, 21, 29.55)):
        for j, y in enumerate((-11.55, 11.55)):
            part(f"Steel/Column{i}_{j}", "SM_PillarA_9M.usd", (x, y, 0), collision=True)
    for i, x in enumerate((-1.5, 7.5, 16.5, 25.5)):
        for j, y in enumerate((-11.55, 11.55)):
            part(f"Steel/Beam{i}_{j}", "SM_BeamA_9M.usd", (x, y, 5.95))
    # 桁架横跨车间，灯具和电缆桥架吊装在真实的支撑结构下方。
    steel = (0.17, 0.22, 0.24)
    for i, x in enumerate((-5.55, 3, 12, 21, 29.55)):
        base = HALL + f"/Steel/Truss{i}"
        for k, z in enumerate((6.15, 7.04)):
            translate_box(
                stage, base + f"/Chord{k}", (x - 0.075, -11.6, z), (x + 0.075, 11.6, z + 0.09), steel
            )
        for j in range(12):
            y = -11.55 + (j + 0.5) * 1.925
            brace = UsdGeom.Cube.Define(stage, base + f"/Web{j}")
            brace.CreateSizeAttr(1.0)
            brace.CreateDisplayColorAttr([steel])
            brace.AddTranslateOp().Set((x, y, 6.64))
            brace.AddRotateXOp().Set(24.8 if j % 2 else -24.8)
            brace.AddScaleOp().Set((0.07, 2.1, 0.07))
    for j, y in enumerate((-6.7, 6.7)):
        translate_box(
            stage, HALL + f"/Steel/LightRail{j}", (-5.6, y - 0.045, 6.13), (29.6, y + 0.045, 6.24), steel
        )
    plinth = (.25,.29,.29)
    for side, y in enumerate((-11.86,11.86)):
        translate_box(stage,HALL+f"/Shell/KickSide{side}",(-5.89,y-.05,0),(29.89,y+.05,.16),plinth,True)
    for end, x in enumerate((-5.86,29.86)):
        translate_box(stage,HALL+f"/Shell/KickEnd{end}",(x-.05,-11.86,0),(x+.05,11.86,.16),plinth,True)
    hall_roof(stage)
    # 收货门面向场内物流暂存区。
    for i, y in enumerate((-6.1, 5.4)):
        translate_box(
            stage,
            HALL + f"/Receiving/Shutter{i}",
            (29.76, y - 1.9, 0.01),
            (29.86, y + 1.9, 3.45),
            (0.26, 0.34, 0.39),
            True,
        )
        for j in range(19):
            z = 0.15 + j * 0.175
            translate_box(
                stage,
                HALL + f"/Receiving/Rib{i}_{j}",
                (29.74, y - 1.88, z),
                (29.77, y + 1.88, z + 0.016),
                (0.17, 0.22, 0.25),
            )
    # 按已量过支撑面的货架装配配方取货格和托盘，不按层板边框最高点悬空堆放。
    for i, (xc, yc) in enumerate(((13.1,8.4),(18.0,8.4),(22.9,8.4),(18.0,-8.5),(22.9,-8.5))):
        recipe = resolve_layout("nv_warehouse", parts, seed=8+i)
        rack = [row for row in recipe if row.get("assembly") == "rack_0"]
        rack_x, rack_y, _ = next(row["position"] for row in rack if row.get("rack_level") == 0)
        for j, row in enumerate(rack):
            if row.get("support_invalid"):
                continue
            x, y, z = row["position"]
            part(
                f"Storage/Rack{i}/Part{j}",
                row["part"],
                (xc + x - rack_x, yc + y - rack_y, z),
                row["yaw_deg"],
            )
        translate_box(
            stage,
            HALL + f"/Storage/Bay{i}",
            (xc - 2.16, yc - 0.61, 0),
            (xc + 2.16, yc + 0.61, 3.1),
            collision=True,
            hidden=True,
        )
    conveyors = roller_line(parts)
    for i, section in enumerate(conveyors):
        part(
            f"Sorting/Belt{i}",
            section["asset"],
            section["placement_m"],
            collision=True,
        )
    for i, x in enumerate((7.5, 10.5, 13.5)):
        part(f"Packing/Bench{i}", "packing_table.usd", (x, 3.75, 0), collision=True)
    for i, (x, y) in enumerate(((21, 4.62), (23.1, 4.62), (25.3, 4.62), (25.3, 6.15), (25, -4.4), (27, -4.4), (22, -5.3))):
        _, hi = part(f"Receiving/Pallet{i}", "SM_PaletteA_01.usd", (x, y, 0), collision=True)
        part(f"Receiving/Crate{i}", "SM_CratePlastic_A_01.usd", (x, y, float(hi[2])), collision=True)
    part("Service/Trolley", "SM_PushcartA_02.usd", (5.15, 5.55, 0), 90, True)
    part("Packing/Dolly", "dolly.usd", (15.4, 3.8, 0), 90, True)
    process_bay = build_process_bay(stage, out, translate_box, part, sign)
    sign(stage, out, "Receiving", "收货月台", "R–01   /   RECEIVING", (29.70, -6.1, 4.03), 3.2, 0.8)
    # 辅助按钮盒保留本机 SimReady 原版外观，在输送线支柱上安装。
    for i, y in enumerate((0.48, 4.4)):
        x = 12.4 if i == 0 else 11.8
        base = HALL + f"/Sorting/PanelPost{i}"
        translate_box(
            stage, base + "/Post", (x - 0.13, y - 0.14, 0), (x, y + 0.14, 1.47), (0.21, 0.27, 0.29), True
        )
        obj = UsdGeom.Xform.Define(stage, base + "/SimReady")
        obj.AddTranslateOp().Set((x, y, 1.04))
        obj.GetPrim().GetReferences().AddReference(os.path.relpath(PANEL.resolve(strict=True), out))
        # SimReady 默认基础层也带刚体。辅助盒固定挂装，外层包络承担导航碰撞。
        panel_prim = obj.GetPrim()
        for child in Usd.PrimRange(panel_prim):
            if child.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(child).CreateRigidBodyEnabledAttr(False)
            if child.IsA(UsdPhysics.Joint):
                UsdPhysics.Joint(child).CreateJointEnabledAttr(False)
        translate_box(
            stage,
            base + "/PanelEnvelope",
            (x, y - 0.10, 1.04),
            (x + 0.155, y + 0.10, 1.40),
            collision=True,
            hidden=True,
        )
    # 可见的通道边线不设碰撞。
    for i, y in enumerate((.68, 3.04)):
        translate_box(
            stage,
            HALL + f"/Marking/Aisle{i}",
            (4.53, y - 0.035, 0.003),
            (28.2, y + 0.035, 0.005),
            (0.85, 0.58, 0.18),
        )
    for i,(x,ya,yb) in enumerate(((.53,-3.98,5.12),(2.62,-3.98,-.72),(2.62,1.79,5.12))):
        translate_box(stage,HALL+f"/Marking/Switchgear{i}",(x,ya,.003),(x+.045,yb,.005),(.70,.51,.19))
    for i, x in enumerate((-0.1, 5.9, 11.9, 17.9, 23.9)):
        for j, y in enumerate((-6.7, 6.7)):
            translate_box(
                stage,
                HALL + f"/Lights/Case{i}_{j}",
                (x - 1.4, y - 0.14, 5.4),
                (x + 1.4, y + 0.14, 5.52),
                (0.8, 0.84, 0.85),
            )
            for k, dx in enumerate((-0.95, 0.95)):
                translate_box(
                    stage,
                    HALL + f"/Lights/Hanger{i}_{j}_{k}",
                    (x + dx - 0.012, y - 0.012, 5.51),
                    (x + dx + 0.012, y + 0.012, 6.14),
                    steel,
                )
            lamp = UsdLux.RectLight.Define(stage, HALL + f"/Lights/Strip{i}_{j}")
            lamp.AddTranslateOp().Set((x, y, 5.38))
            lamp.CreateWidthAttr(2.8)
            lamp.CreateHeightAttr(0.25)
            lamp.CreateIntensityAttr(8000.0)
    # 西端高窗用向内的面光模拟透射；天窗下的宽面光补偿实时渲染缺少的顶棚反射。
    for i,y in enumerate((-6.,0.,6.)):
        day = UsdLux.RectLight.Define(stage,HALL+f"/Lights/WestDaylight{i}")
        day.AddTranslateOp().Set((-5.80,y,4.69))
        day.AddRotateYOp().Set(-90)
        day.CreateWidthAttr(2.5)
        day.CreateHeightAttr(5.6)
        day.CreateColorAttr((.90,.95,1.))
        day.CreateIntensityAttr(16800.0)
    for i,y in enumerate((-8.,0.,8.)):
        bounce = UsdLux.RectLight.Define(stage,HALL+f"/Lights/DaylightBounce{i}")
        bounce.AddTranslateOp().Set((16.,y,6.76))
        bounce.CreateWidthAttr(7.0)
        bounce.CreateHeightAttr(4.1)
        bounce.CreateIntensityAttr(8000.0)
    for i,y in enumerate((-4.0,5.45)):
        translate_box(stage,HALL+f"/Lights/InspectionAnchor{i}",(1.49,y-.04,6.18),(3.0,y+.04,6.25),steel)
    translate_box(stage,HALL+"/Lights/InspectionRail",(1.49,-4.04,6.18),(1.55,5.49,6.25),steel)
    for i,y in enumerate((-2.8,1.8,4.2)):
        translate_box(stage,HALL+f"/Lights/InspectionCase{i}",(1.38,y-1.06,4.53),(1.66,y+1.06,4.63),(.74,.77,.76))
        for j,off in enumerate((-.78,.78)):
            translate_box(stage,HALL+f"/Lights/InspectionWire{i}_{j}",(1.514,y+off-.006,4.62),(1.526,y+off+.006,6.19),steel)
        lamp=UsdLux.RectLight.Define(stage,HALL+f"/Lights/InspectionStrip{i}")
        lamp.AddTranslateOp().Set((1.52,y,4.50))
        lamp.CreateWidthAttr(.26)
        lamp.CreateHeightAttr(2.1)
        lamp.CreateIntensityAttr(11200.0)
    sky = UsdLux.DomeLight.Define(stage, "/World/Lighting/Ambient")
    sky.CreateIntensityAttr(850.0)
    key = UsdLux.DistantLight.Define(stage, "/World/Lighting/Daylight")
    key.CreateIntensityAttr(1700.0)
    key.CreateAngleAttr(9.0)
    key.AddRotateXYZOp().Set((32.0, -22.0, -24.0))
    phys = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    phys.CreateGravityDirectionAttr((0.0, 0.0, -1.0))
    phys.CreateGravityMagnitudeAttr(9.81)
    PhysxSchema.PhysxSceneAPI.Apply(phys.GetPrim()).CreateTimeStepsPerSecondAttr(PHYSICS_HZ)
    carrier = UsdGeom.Xform.Define(stage, "/World/Carrier")
    carrier.AddTranslateOp().Set((*SPAWN[:2], 0.0))
    carrier.AddRotateZOp().Set(SPAWN[2])
    robot_ref = stage.DefinePrim(ROBOT_PRIM, "Xform")
    robot_ref.GetReferences().AddReference(str(robot), "/World/H012Mobile")
    cab = stage.DefinePrim(CABINET_PRIM, "Xform")
    cab.GetReferences().AddReference(str(cabinet))
    d3=UsdGeom.Xform.Define(stage,"/World/D3")
    d3.GetPrim().GetReferences().AddReference(str(D3.resolve(strict=True)),"/D3")
    d3.AddTranslateOp().Set((.05,1.70,0.))
    d3.GetPrim().SetDisplayName("GGD-D3（暂存）")
    for key, (label, (x, y, yaw)) in GOALS.items():
        target = UsdGeom.Xform.Define(stage, "/World/Goals/" + key)
        target.AddTranslateOp().Set((x, y, 0.0))
        target.AddRotateZOp().Set(yaw)
        target.GetPrim().SetDisplayName(label)
    camera(stage, "Overview", (27.8, -8.9, 5.26), (5.0, 0.70, 1.35), 18)
    camera(stage, "Aisle", (24.2, -3.3, 2.8), (6.5, 0.4, 1.03), 21)
    camera(stage, "Cabinet", (2.8, 1.48, 1.88), (-0.12, -0.12, 1.22), 28)
    camera(stage, "Control", (0.66, 0.34, 1.32), (0.215, 0.055, 1.16), 31)
    for name, eye, target, focal in GALLERY_VIEWS.values():
        camera(stage, name, eye, target, focal)
    stage.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/World/Cameras/Overview"}}
    stage.GetRootLayer().Save()
    info = {
        "scene": file.name,
        "scene_sha256": digest(file),
        "description": "原动力柜与 GGD-D3 的操作基准工位",
        "process_bay": {**process_bay, "measured": measure_process_bay(stage)},
        "size_m": [36, 24],
        "map_bounds_xy_m": MAP_BOUNDS,
        "spawn_xy_yaw_deg": SPAWN,
        "goals": {k: {"name": v[0], "xy_yaw_deg": v[1]} for k, v in GOALS.items()},
        "robot": str(robot),
        "robot_sha256": digest(robot),
        "cabinet": str(cabinet),
        "cabinet_sha256": digest(cabinet),
        "d3":str(D3.resolve()), "d3_sha256":digest(D3),
        "cabinet_layers": {
            spec.layer.realPath: digest(spec.layer.realPath)
            for spec in cab.GetPrimStack()
            if spec.layer != stage.GetRootLayer()
        },
        "robot_revision": robot_ref.GetAttribute("routeManager:deliveryRevision").Get(),
        "robot_prim": ROBOT_PRIM,
        "cabinet_prim": CABINET_PRIM,
        "nvidia_modules": used,
        "conveyor_line": conveyors,
        "conveyor_validation": measure_roller_line(stage),
        "sign_revision": "two_readable_faces_v2",
        "simready_source": f"https://huggingface.co/nvidia/simready-assets/tree/{PANEL_REV}/warehouse_EF_electricPanel_a01",
        "simready_sha256": digest(PANEL),
    }
    atomic_json(out / "scene.json", info)
    return stage
