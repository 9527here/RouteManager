"""按现场可见的空间关系手工编排。坐标为本项目设计值，原始扫描仅供人眼对照。"""

import math

import numpy as np
from pxr import UsdGeom

from power_eval.factory.scene import sign

from .layout_building import boundary, gallery, rail, service_building, stair
from .layout_equipment import (
    dock,
    pallet_load,
    pipeway,
    pump,
    rack,
    ring,
    rollers,
    tank,
    tube,
)
from .layout_model import FACTORY

# 厂房规模、原生查看机位、临时柜位、通行验收起终点。
PLANS = {
    "feihua_1f": (
        (54, 30, 7.4),
        "open",
        "cement",
        (-21, -3.6, 2.15),
        (1, 4.2, 1.9),
        (-13, 0, 1.68),
        (7, 2, 1.7),
        (-23, 9),
        (-20, -2),
        (18, -2),
        "开放柱网下穿过多层管廊，楼梯接黄色护栏的平台，面向成片设备。",
    ),
    "feihua_2f": (
        (48, 18, 6.1),
        "hall",
        "process",
        (-18, -2.1, 2.2),
        (2, 2.9, 1.5),
        (-7, -2.6, 1.68),
        (7, 3.1, 1.4),
        (-21, 6.0),
        (-18, 0),
        (19, -1),
        "绿色地坪、红色线界定蓝色换热设备列，检修道通向端部钢梯。",
    ),
    "kemira": (
        (36, 18, 6.4),
        "hall",
        "process",
        (13.6, 0.2, 2.0),
        (-4, 1.1, 1.48),
        (-12.6, -0.38, 1.67),
        (4, 1, 1.35),
        (15.7, 3.85),
        (-13, 0),
        (12, 0),
        "中央绿道右侧依次是卧式金属罐，另一侧是立式设备和循环泵，上方为检修平台。",
    ),
    "jialihe_b": (
        (36, 12, 4.9),
        "hall",
        "tile",
        (-14, 3.3, 1.86),
        (2, 0.5, 1.5),
        (13, 2.6, 1.64),
        (-7, 1.2, 1.5),
        (-15.85, 3.75),
        (-13, 3.3),
        (11.2, 3.3),
        "低位卧罐坐在绿色支墩上，窄检修道贴着侧窗，端部有机泵和平台。",
    ),
    "basf": (
        (84, 42, 8.0),
        "yard",
        "road",
        (-30, -3.8, 3.5),
        (4, 5, 2.9),
        (22, 1.0, 1.76),
        (0, -1.5, 1.8),
        (-39, -13),
        (-33, -2),
        (31, -2),
        "露天工艺区以架空管廊跨越道路，一侧为储罐与围堰，另一侧为建筑和绿化缓冲带。",
    ),
    "basf_clear": (
        (84, 42, 8.0),
        "yard",
        "road",
        (31, -9.0, 3.4),
        (0, 4, 2.4),
        (-21, -3.0, 1.72),
        (17, -4, 1.7),
        (-39, -13),
        (-33, -2),
        (31, -2),
        "同一厂区晴天采集，从厂房立面和低围堰一侧观察道路与架空管廊。",
    ),
    "lijia": (
        (42, 24, 7.4),
        "hall",
        "test",
        (-15, -7.8, 3.8),
        (3.7, 2.9, 0.95),
        (-7, 0, 1.7),
        (8, 3.8, 0.55),
        (-18, 8.8),
        (-16, -2),
        (16, -2),
        "橙色测试坡道组成独立试验带，蓝色训练架、红色上墙管线与环场通道分开。",
    ),
    "fuzhou": (
        (42, 24, 8.4),
        "hall",
        "test",
        (-13, -6, 2.5),
        (2.0, 1.4, 1.65),
        (-11, 6.0, 1.78),
        (9, 3, 1.6),
        (-18, 8.2),
        (-14, -4),
        (15, -4),
        "高窗大厅内保留高压试验台、绝缘柱和红白围栏，原开关柜列所在区域腾空。",
    ),
    "quanzhou": (
        (10.8, 8.4, 3.5),
        "room",
        "room",
        (3.72, -1.75, 1.64),
        (-3.1, 1.1, 1.16),
        (3.8, -0.65, 1.60),
        (-3.4, -0.2, 1.42),
        (-4.12, 1.75),
        (-3.5, -0.55),
        (3.1, -0.55),
        "小型配电间有平行黄色走线、端部检修位和上方电缆桥架，腾空两侧柜列。",
    ),
    "quanzhou_empty": (
        (12.6, 9.0, 3.7),
        "room",
        "room",
        (-4.5, -3.1, 1.68),
        (2.1, 1.14, 1.18),
        (4.85, 0.28, 1.63),
        (-3.75, -0.25, 1.34),
        (4.87, 1.77),
        (-4.1, -0.60),
        (4.1, -0.60),
        "无人采集从相反端观察双侧通道，窗边工作台与端部横向走线仍可见。",
    ),
    "quanzhou_3": (
        (16.8, 10.8, 4.05),
        "room",
        "room",
        (5.85, -2.25, 1.76),
        (-3.85, 1.1, 1.15),
        (3.4, -2.2, 1.63),
        (-3.4, 1.1, 1.2),
        (-6.91, 2.35),
        (-5, -1.1),
        (5, -1.1),
        "较宽的配电间，黄色走线在端部拐弯，侧向留有检修和进出空间。",
    ),
    "pallet_warehouse": (
        (42, 30, 7.2),
        "hall",
        "cement",
        (-18.3, -13.4, 3.2),
        (-1.5, 0.25, 1.30),
        (-7, -6.4, 1.76),
        (10, -4.6, 1.4),
        (-18, 10.7),
        (-16, -8),
        (16, -8),
        "收货缓冲区、成排托盘货架、横向通车口和打包台。",
    ),
    "robot_assembly": (
        (30, 18, 5.9),
        "hall",
        "test",
        (-7.0, -0.75, 2.05),
        (-2.1, 2.6, 0.96),
        (1.25, 0.42, 1.73),
        (3.2, 3.05, 1.02),
        (-12.5, 6.25),
        (-10, -3.35),
        (11, -3.35),
        "滚筒输送段穿过装配和检查工位，线侧 RM65 与物料周转区分开。",
    ),
}


def lines(h, w, y1, y2, c="yellow", start=None, end=None):
    p = h.group("Markings/Main", "主通道边线", "地面标记")
    for i, y in enumerate((y1, y2)):
        h.marking(
            p,
            f"Edge{i}",
            (start if start is not None else -w / 2 + 1, y),
            (end if end is not None else w / 2 - 1, y),
            0.085,
            c,
        )


def feihua_ground(h):
    service_building(h, "Buildings/EastService", (24.05, 6.70), -90, 10.8, 5.3, 6.1)

    pipeway(h, "Process/NorthSpine", (1, 2.8), 45, 3.1, 4.6, count=5)
    pipeway(h, "Process/SouthRack", (-4, -7), 32, 2.3, 3.7, count=3)
    pipeway(h, "Process/CrossSpine", (15, 3.7), 16, 2.15, 5.8, 90, count=3)
    gallery(h, "Access/Mezzanine", (-7.5, 9.1), 14, 2.1, 2.55)
    stair(h, "Access/PlatformStair", (-17.2, 9.1), run=2.8, rise=2.55)
    for i, x in enumerate((-7, 0.2, 9, 17)):
        if i % 2:
            pump(h, f"Process/Pump{i}", (x, 6.4))
        else:
            tank(h, f"Process/Vessel{i}", (x, 7.7), 3.55, 0.88, vertical=True)
    for i, x in enumerate((-17, -11, 2, 8)):
        dock(h, f"Process/IBC{i}", (x, -9.6), "ibcTank_steel_stainless_a01")
    lines(h, 51, -3.8, -0.95, "ivory")


def feihua_upper(h):
    for i, x in enumerate((-14, -6, 2, 10)):
        g = h.group(f"Process/Exchanger{i}", "翅片换热设备", "换热器", (x, 3.7))
        h.box(g + "/Plinth", (0, 0, 0.15), (6.8, 2.0, 0.30), "teal", collision=True)
        for j, xx in enumerate((-2.95, 2.95)):
            for k, y in enumerate((-0.86, 0.86)):
                h.box(g + f"/Leg{j}_{k}", (xx, y, 0.74), (0.13, 0.13, 1.03), "teal")
        for j in range(48):
            xx = -2.91 + j * 0.124
            h.box(g + f"/Fin{j}", (xx, 0, 1.66), (0.035, 1.49, 1.33), "stainless")
        for k, y in enumerate((-0.80, 0.80)):
            for j, z in enumerate((1, 2.36)):
                h.box(g + f"/Frame{k}_{j}", (0, y, z), (6.18, 0.13, 0.16), "blue")
        for z in (1.24, 1.63, 2.02):
            tube(
                h,
                g + f"/Manifold{int(z * 100)}",
                [(-3.25, -0.62, z), (-3.25, -1.08, z), (3.20, -1.08, z), (3.20, -0.62, z)],
                0.091,
                "zinc",
                0.2,
            )
        h.block(g, (-3.32, -1.19, 0), (3.3, 1, 2.45))
        pump(h, f"Service/Pump{i}", (x, -6.5))
    pipeway(h, "Services/Headers", (0, 6.7), 35, 1.25, 3.1, count=3)
    gallery(h, "Access/EastLanding", (17.7, 4.0), 3.6, 1.6, 1.5)
    stair(h, "Access/Steps", (13.9, 4.0), run=2.1, rise=1.5)
    lines(h, 44, -4.15, 1.28, "red")


def kemira(h):
    for i, x in enumerate((-10.5, -5.2, 0.1, 5.4, 10.7)):
        tank(
            h,
            f"Storage/Horizontal{i}",
            (x, 4.37),
            4.28,
            1.08,
            yaw=90,
            base="concrete",
            tag="不锈钢卧罐",
        )
    for i, x in enumerate((-8, -2, 5, 11)):
        tank(
            h,
            f"Service/Vertical{i}",
            (x, -4.93),
            3.58 if i % 2 else 3.14,
            0.86 if i % 2 else 1.05,
            vertical=True,
            finish="stainless",
            base="steel",
        )
        pump(h, f"Service/Pump{i}", (x + 1.77, -3.83), 90)
    gallery(h, "Access/TankWalk", (0.2, 6.85), 28, 1.22, 3.6)
    stair(h, "Access/EndStair", (-16.6, 6.85), run=2.8, rise=3.6)
    h.box(
        h.group("Storage/Curb", "罐区挡边", "基础") + "/Concrete",
        (0.35, 1.95, 0.18),
        (26.9, 0.16, 0.36),
        "yellow",
        collision=True,
    )
    pipeway(h, "Service/Manifold", (1, -6.9), 26, 1.1, 3.6, count=3)
    lines(h, 32, -1.76, 1.62, "yellow")


def jialihe(h):
    for i, x in enumerate((-10.8, -3.5, 4.0, 11.5)):
        tank(
            h,
            f"Storage/WhiteTank{i}",
            (x, -0.78),
            4.55,
            1.05,
            yaw=90,
            finish="pearl",
            base="teal",
            tag="白色卧罐 · 绿支座",
        )
    h.box(
        h.group("Storage/TiledPlinth", "瓷砖设备台基", "基础") + "/Deck",
        (0, -0.88, 0.065),
        (28.8, 5.97, 0.13),
        "ivory",
        collision=True,
    )
    # 支墩与地坪共面；抬起同一组设备到实际承托台面。
    for i in range(4):
        p = h.stage.GetPrimAtPath(FACTORY + f"/Storage/WhiteTank{i}")
        op = UsdGeom.Xformable(p).GetOrderedXformOps()[0]
        x, y, _ = op.Get()
        op.Set((x, y, 0.13))
    pipeway(h, "Services/Header", (0, -4.65), 27, 0.92, 3.76, count=3)
    service = h.group("Services/Overhead", "窗侧顶棚管线", "管廊")
    for j, (y, z, r, color) in enumerate(
        ((3.52, 4.29, 0.074, "red"), (3.88, 4.30, 0.065, "zinc"), (4.15, 4.18, 0.047, "graphite"))
    ):
        tube(h, service + f"/Line{j}", [(-17, y, z), (17, y, z)], r, color)
        for i, x in enumerate(np.arange(-15, 16, 3.0)):
            ring(h, service + f"/Clamp{j}_{i}", [x, y, z], r + 0.006, 0.012, "steel", "x")

    dock(h, "Service/Air", (-12, -4.55), "equipment_airCompressor_a01")
    lines(h, 33, 2.42, 4.72)
    gallery(h, "Access/EndLanding", (14.7, 3.4), 2.0, 1.35, 0.84)
    stair(h, "Access/LowSteps", (12.45, 3.4), run=1.25, rise=0.84)


def basf_yard(h):
    # 两次采集采用同一厂区布局，只改变观察位置和天气。
    w = 84
    lines(h, w, -4.92, 0.45, "yellow")
    p = h.group("Yard/Crossing", "道路交叉口", "地面标记")
    for i, x in enumerate(np.arange(-0.95, 1.7, 0.52)):
        h.marking(p, f"Stripe{i}", (x, -4.65), (x, 0.18), 0.24, "ivory")
    boundary(h, "WorkshopFront", (2, -15.4), 61, 90, 7.5, "windows")
    hall = h.group("Buildings/SouthWing", "沿路厂房", "建筑围护", (2, -18.06))
    h.box(hall + "/Rear", (0, -2.57, 3.8), (61, 0.25, 7.6), "plaster", collision=True)
    h.box(hall + "/Roof", (0, 0, 7.6), (62, 5.65, 0.22), "shell")
    for j, x in enumerate((-30.4, 30.4)):
        h.box(hall + f"/Side{j}", (x, 0, 3.8), (0.26, 5.3, 7.6), "plaster", collision=True)
    for i, x in enumerate((-20.0, -9, 2.0, 13.0, 24.0)):
        tank(
            h,
            f"Process/Vessel{i}",
            (x, 11.4),
            4.95 if i in (0, 2, 3) else 4.1,
            1.55 if i != 3 else 1.95,
            vertical=True,
            finish="shell" if i % 2 else "stainless",
            base="concrete",
            tag="工艺立罐",
        )
    pipeway(h, "Process/PipeSpine", (0, 5.35), 67, 2.65, 4.25, count=5)
    pipeway(
        h,
        "Process/BridgeWest",
        (-15, 0),
        17.5,
        2.05,
        6.05,
        90,
        count=4,
        frames=(-8.4, -5.8, 1.65, 8.4),
    )
    pipeway(
        h,
        "Process/BridgeEast",
        (17, 0),
        18.5,
        2.10,
        6.05,
        90,
        count=4,
        frames=(-8.9, -5.85, 1.65, 8.9),
    )
    for i, x in enumerate((-16, -4, 8, 20)):
        pump(h, f"Process/Pump{i}", (x, 8.45))
    fence = h.group("Yard/Bund", "罐区低围堰", "基础")
    for j, y in enumerate((3.0, 17.8)):
        for i, (x, width) in enumerate(((-17, 25), (15, 26))):
            h.box(
                fence + f"/Bund{j}_{i}", (x, y, 0.28), (width, 0.26, 0.56), "concrete", collision=True
            )
    for j, x in enumerate((-29.4, 28.1)):
        h.box(fence + f"/Return{j}", (x, 10.45, 0.28), (0.26, 14.9, 0.56), "concrete", collision=True)
    service_building(h, "Buildings/BackShop", (3, 23.95), 0, 52.0, 8.40, 6.60)
    service_building(h, "Buildings/UtilityWing", (37.25, 8.85), -90, 12.0, 6.6, 5.20)
    yard = h.group("Yard/Perimeter", "厂界及远处铺装", "室外场地")
    h.box(yard + "/Surround", (0, 0, -0.37), (270, 230, 0.50), "concrete")
    for i, x in enumerate((-40.8, 40.8)):
        for j, y in enumerate(np.arange(-15.0, 18.0, 3.1)):
            h.rod(yard + f"/EndPost{i}_{j}", (x, y, 0), (x, y, 1.30), 0.042, "steel")
        for j, z in enumerate((0.32, 0.88, 1.24)):
            h.rod(yard + f"/EndRail{i}_{j}", (x, -15, z), (x, 16.2, z), 0.035, "steel")
    for i, x in enumerate((-23, -5.2, 9.7, 25.7)):
        p = h.group(f"Yard/Planting{i}", "路旁绿化带", "绿化", (x, -9.85))
        h.box(p + "/Edging", (0, 0, 0.15), (6.3, 1.8, 0.30), "concrete", collision=True)
        for k in range(5):
            h.plant(
                p + f"/Shrub{k}",
                "shrub_01",
                (-2.31 + k * 1.17, (-1) ** k * 0.16, 0.29),
                0.75 + 0.10 * (k % 3),
                31 * (k + i),
            )
        h.plant(p + "/ShadeTree", "tree_small_02", (0, 0, 0.27), 3.6 + 0.35 * (i % 3), 27 + 33 * i)
    for i, x in enumerate(np.arange(-34, 38, 7.1)):
        h.plant(
            yard + f"/OuterTree{i}",
            "tree_small_02",
            (x, 25 + (i % 3) * 1.9, -0.12),
            5.5 + 0.5 * (i % 4),
            i * 47,
        )
    for i, x in enumerate((-22, 0, 22)):
        p = h.group(f"Yard/Light{i}", "道路灯杆", "照明", (x, -6.25))
        h.rod(p + "/Pole", (0, 0, 0), (0, 0, 5.05), 0.073, "zinc")
        tube(h, p + "/Arm", [(0, 0, 4.8), (0, 0, 5.21), (0, 1.23, 5.21)], 0.050, "zinc")
        h.box(p + "/Lamp", (0, 1.13, 5.14), (0.37, 0.73, 0.12), "graphite")


def ramp(h, name, xy, length, width, height, profile):
    p = h.group(name, "车辆坡道与路面测试段", "试验设施", xy)
    pts = []
    ids = []
    counts = []
    for i, (t, z) in enumerate(profile):
        x = t * length - length / 2
        pts.extend(
            [
                (x, -width / 2, 0),
                (x, width / 2, 0),
                (x, width / 2, max(0.012, z * height)),
                (x, -width / 2, max(0.012, z * height)),
            ]
        )
        if i:
            for a, b in ((0, 1), (1, 2), (2, 3), (3, 0)):
                ids.extend([4 * (i - 1) + a, 4 * i + a, 4 * i + b, 4 * (i - 1) + b])
                counts.append(4)
    ids.extend([0, 1, 2, 3, len(pts) - 1, len(pts) - 2, len(pts) - 3, len(pts) - 4])
    counts.extend([4, 4])
    mesh = UsdGeom.Mesh.Define(h.stage, p + "/Ramp")
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexIndicesAttr(ids)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateSubdivisionSchemeAttr("none")
    h.paint(mesh, "orange")
    from pxr import UsdPhysics

    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    for i, x in enumerate(np.linspace(-length * 0.44, length * 0.44, math.ceil(length / 0.48))):
        z = float(
            np.interp(x / length + 0.5, [t for t, z in profile], [z * height for t, z in profile])
        )
        for k, sg in enumerate((-1, 1)):
            h.box(
                p + f"/Edge{k}_{i}",
                (x, sg * (width / 2 + 0.008), z * 0.5),
                (0.20, 0.022, max(z * 0.90, 0.019)),
                "graphite" if i % 2 else "yellow",
            )


def lijia(h):
    for i, (x, y, l, w, z, profile) in enumerate(
        (
            (-5.2, 3.9, 9.2, 2.65, 1.05, [(0, 0), (0.28, 1), (0.70, 1), (1, 0)]),
            (
                6.8,
                3.9,
                9.5,
                2.65,
                0.70,
                [(0, 0), (0.18, 0.9), (0.32, 0.3), (0.48, 1), (0.65, 0.32), (0.82, 0.86), (1, 0)],
            ),
            (0.8, 8.15, 16.0, 2.15, 0.52, [(0, 0), (0.25, 1), (0.75, 1), (1, 0)]),
        )
    ):
        ramp(h, f"Track/Ramp{i}", (x, y), l, w, z, profile)
    # 防滑筋跟随坡面，侧缘条与试验段等高。
    tracks = h.group("Track/TransverseRibs", "坡面防滑条", "试验设施")
    for k, (x0, y0, length, width, z, profile) in enumerate(
        (
            (-5.2, 3.9, 9.2, 2.62, 1.05, [(0, 0), (0.28, 1), (0.70, 1), (1, 0)]),
            (
                6.8,
                3.9,
                9.5,
                2.62,
                0.70,
                [(0, 0), (0.18, 0.9), (0.32, 0.3), (0.48, 1), (0.65, 0.32), (0.82, 0.86), (1, 0)],
            ),
        )
    ):
        for i, t in enumerate(np.arange(0.045, 0.976, 0.042)):
            zz = z * np.interp(t, [a for a, b in profile], [b for a, b in profile])
            h.box(
                tracks + f"/Rib{k}_{i}",
                (x0 + (t - 0.5) * length, y0, zz + 0.012),
                (0.052, width, 0.032),
                "wood",
            )
    comp = h.group("Track/TrainingRig", "蓝色设备试验架", "试验设施", (-7, -7))
    for i, x in enumerate((-2.1, 0, 2.1)):
        for j, y in enumerate((-0.8, 0.8)):
            h.box(comp + f"/Post{i}_{j}", (x, y, 0.82), (0.085, 0.085, 1.64), "blue", collision=True)
    for j, y in enumerate((-0.8, 0.8)):
        h.box(comp + f"/Top{j}", (0, y, 1.63), (4.3, 0.09, 0.10), "blue")
        tube(
            h,
            comp + f"/Line{j}",
            [(-2.1, y, 0.84), (-1.6, y, 0.84), (-1.6, y, 0.53), (2.1, y, 0.53)],
            0.043,
            "zinc",
        )
    gallery(h, "Access/Observation", (-3.2, -10.1), 17.4, 1.3, 2.55)
    stair(h, "Access/Steps", (-15.4, -10.1), run=3.55, rise=2.55)
    for i, y in enumerate((-11.72, 11.72)):
        tube(
            h,
            comp.replace("Track/TrainingRig", "Services") + f"/Main{i}",
            [(-20, y, 4.26), (20, y, 4.26)],
            0.066,
            "red",
        )
    lines(h, 38, -3.6, -0.45, "ivory")


def fuzhou(h):
    p = h.group("Testing/HVBench", "高压试验台与绝缘柱", "试验设施", (3, 3.35))
    h.box(p + "/Base", (0, 0, 0.14), (12, 4, 0.28), "concrete", collision=True)
    for i, x in enumerate((-3.7, 0, 3.6)):
        z = (3.45, 4.35, 3.0)[i]
        h.rod(p + f"/Column{i}", (x, 0, 0.28), (x, 0, z), 0.22, "ceramic")
        for j, q in enumerate(np.arange(0.55, z - 0.10, 0.145)):
            h.oval(
                p + f"/Insulator{i}_{j}",
                (x, 0, q),
                (0.37, 0.37, 0.074),
                "ceramic" if i != 1 else "pearl",
            )
        h.rod(p + f"/Head{i}", (x, 0, z - 0.10), (x, 0, z + 0.18), 0.34, "zinc")
        ring(h, p + f"/Corona{i}", [x, 0, z + 0.29], 0.62, 0.10, "stainless")
    tube(
        h,
        p + "/Bus",
        [(-3.7, 0.02, 3.70), (-2.3, 0.02, 3.70), (-1.6, 0.02, 4.62), (0, 0.02, 4.62)],
        0.052,
        "zinc",
    )
    h.block(p, (-6, -2, 0), (6, 2, 4.8))
    g = h.group("Testing/Perimeter", "红白色活动围栏", "防护设施")
    for i, x in enumerate(np.arange(-5.7, 11.2, 0.87)):
        h.beam(g + f"/Rise{i}", (x, 0.66, 0.22), (x + 0.85, 0.66, 1.13), 0.052, 0.052, "red")
        h.beam(g + f"/Fall{i}", (x, 0.66, 1.13), (x + 0.85, 0.66, 0.22), 0.052, 0.052, "ivory")
        if i % 3 == 0:
            h.rod(g + f"/Post{i}", (x, 0.66, 0), (x, 0.66, 1.22), 0.051, "yellow")
            h.box(g + f"/Foot{i}", (x, 0.66, 0.07), (0.34, 0.40, 0.14), "graphite")
    h.block(g, (-5.9, 0.45, 0), (11.6, 0.87, 1.20))
    test = h.group("Testing/Instrument", "水平试验器与绝缘支座", "试验设施", (-8.2, 2.8))
    for i, xx in enumerate((-1.55, 1.55)):
        h.box(test + f"/Plinth{i}", (xx, 0, 0.17), (0.96, 1.26, 0.34), "concrete", collision=True)
        h.rod(test + f"/Support{i}", (xx, 0, 0.34), (xx, 0, 1.04), 0.20, "ceramic")
        for j, z in enumerate(np.arange(0.47, 1.03, 0.105)):
            h.oval(test + f"/Skirt{i}_{j}", (xx, 0, z), (0.29, 0.29, 0.056), "ceramic")
    h.rod(test + "/Shell", (-2.48, 0, 1.37), (2.48, 0, 1.37), 0.47, "stainless")
    for i, x in enumerate((-2.48, -1.10, 1.10, 2.48)):
        ring(h, test + f"/Flange{i}", [x, 0, 1.37], 0.475, 0.043, "zinc", "x")
    for i, x in enumerate((-2.48, 2.48)):
        h.oval(test + f"/End{i}", (x, 0, 1.37), (0.32, 0.46, 0.46), "stainless")
    h.block(test, (-2.78, -0.65, 0), (2.78, 0.65, 1.9))
    dock(h, "Support/Bench", (-9, 5.2), "packing_table.usd", 90)
    lines(h, 38, -5.10, -2.20, "yellow")


def electrical(h, key, w, d, height):
    a = h.group("Service/CableTrays", "顶部电缆桥架", "建筑机电")
    for n, yy in enumerate((-d * 0.21, d * 0.30)):
        h.box(a + f"/Tray{n}", (0, yy, height - 0.40), (w - 0.38, 0.22, 0.074), "zinc")
        for j in range(3):
            h.rod(
                a + f"/Cable{n}_{j}",
                (-w / 2 + 0.25, yy + (j - 1) * 0.049, height - 0.335),
                (w / 2 - 0.25, yy + (j - 1) * 0.049, height - 0.335),
                0.019,
                "graphite",
            )
        for j, x in enumerate(np.arange(-w / 2 + 0.68, w / 2, 1.85)):
            h.rod(a + f"/Hanger{n}_{j}", (x, yy, height - 0.44), (x, yy, height), 0.014, "steel")
    yy = -0.66 if key != "quanzhou_3" else -1.05
    lines(h, w, yy - 0.7, yy + 0.7)
    p = h.group("Markings/End", "端部跨道及作业区", "地面标记")
    if key == "quanzhou_3":
        for i, x in enumerate((-w * 0.25, w * 0.30)):
            h.marking(p, f"Return{i}", (x, yy + 0.7), (x, d * 0.34))
            h.marking(p, f"Bay{i}", (x, d * 0.34), (x + 1.85, d * 0.34))
    else:
        x = w / 2 - 1.23 if key == "quanzhou" else -w / 2 + 1.35
        h.marking(p, "EndLine", (x, yy - 0.73), (x, d * 0.34))
    x = 0.4 if key == "quanzhou" else (2.8 if key == "quanzhou_3" else -1.95)
    dock(h, "Service/Bench", (x, d / 2 - 0.72), "packing_table.usd")
    board = h.group("Service/WallBoard", "壁挂工作记录板", "墙面构件", (0.5, -d / 2 + 0.14))
    h.box(board + "/Frame", (0, 0, 1.66), (2.48, 0.095, 0.88), "zinc")
    h.box(board + "/Face", (0, 0.06, 1.66), (2.39, 0.026, 0.81), "ivory")
    trench = h.group("Service/FloorTrench", "原柜列边的电缆沟盖板", "建筑机电")
    for j, y in enumerate((yy - 1.33, yy + 1.48)):
        for i, xx in enumerate(np.arange(-w * 0.37, w * 0.39, 0.82)):
            h.box(trench + f"/Cover{j}_{i}", (xx, y, 0.007), (0.803, 0.32, 0.012), "concrete")
            for k, dx in enumerate((-0.29, 0.29)):
                h.box(
                    trench + f"/Handle{j}_{i}_{k}", (xx + dx, y, 0.017), (0.049, 0.014, 0.008), "steel"
                )
    wall = h.group("Service/AirReturn", "墙面回风百叶", "建筑机电", (w * 0.5 - 0.19, -d * 0.29))
    h.box(wall + "/Frame", (0, 0, 2.06), (0.09, 1.0, 0.52), "zinc")
    for k, z in enumerate(np.linspace(1.86, 2.26, 9)):
        h.box(wall + f"/Louver{k}", (-0.062, 0, z), (0.041, 0.89, 0.024), "graphite")
    if key == "quanzhou_3":
        rail(h, a + "/HatchRail", (5.3, 3.34), (6.83, 3.34), height=0.85)


def warehouse(h):
    for i, y in enumerate((-4.25, 1.32, 6.45)):
        for j, x in enumerate((-5.5, 7.55)):
            rack(h, f"Racks/Row{i}/Run{j}", (x, y), bays=2, variant=i * 2 + j)
    for i, (x, y) in enumerate(
        ((-15, -1), (-15, 1.3), (-13, 1.3), (-14, 4), (-13.7, 6.5), (15, -2), (15, 0.42))
    ):
        pallet_load(h, f"Buffer/Pallet{i}", (x, y), i)
    dock(h, "Handling/Forklift", (-12, -8.9), "vehicle_forklift_orange_a01", 68)
    dock(h, "Handling/PalletJack", (14, 8.8), "palletJack_lowProfile_a01", 65)
    for i, y in enumerate((2.9, 6.0, 9.3)):
        dock(h, f"Shipping/Bench{i}", (18.15, y), "packing_table.usd", 90)
    lines(h, 38, -10.85, -7.67, "ivory")
    p = h.group("Markings/Crossing", "人行横道与收货区", "地面标记")
    for i, x in enumerate(np.arange(-1.9, 1.1, 0.44)):
        h.marking(p, f"Stripe{i}", (x, -10.7), (x, -7.82), 0.20, "ivory")
    sign(
        h.stage,
        h.out,
        "Dispatch",
        "复核打包",
        "OUTBOUND",
        (20.84, 4.4, 3.19),
        3.0,
        0.75,
        parent=FACTORY,
    )


def assembly(h):
    rollers(h, "Transfer/LineWest", (-5.1, 2.2))
    rollers(h, "Transfer/LineEast", (2.54, 2.2))
    # 两段独立输送单元间留出定位工装，不把未连接的段冒充连续输送面。
    from power_eval.factory.conveyor import measure_roller_line

    measured = [
        measure_roller_line(h.stage, FACTORY + "/Ground/Foundation", FACTORY + "/Transfer/" + n)
        for n in ("LineWest", "LineEast")
    ]
    height = measured[0]["deck_min_max_m"][1]
    left = measured[0]["sections"][-1]["roller_x_range_m"][1] + 0.012
    right = measured[1]["sections"][0]["roller_x_range_m"][0] - 0.012
    width = right - left
    platform = h.group("Transfer/Positioning", "工件托盘定位台", "装配工装", ((left + right) / 2, 2.2))
    h.box(platform + "/Datum", (0, 0, height - 0.035), (width, 0.82, 0.070), "zinc", collision=True)
    for i, xx in enumerate((-width * 0.38, width * 0.38)):
        for j, y in enumerate((-0.32, 0.32)):
            h.box(
                platform + f"/Foot{i}{j}", (xx, y, 0.033), (0.14, 0.14, 0.066), "zinc", collision=True
            )
            h.box(
                platform + f"/Leg{i}{j}",
                (xx, y, height / 2),
                (0.065, 0.065, height - 0.04),
                "steel",
                collision=True,
            )
    h.box(platform + "/CrossMember", (0, 0, height * 0.38), (width - 0.09, 0.07, 0.09), "steel")
    for i, x in enumerate((-4.65, 2.98)):
        p = h.group(
            f"Assembly/Station{i}",
            "RM65 装配工位" if not i else "RM65 检查工位",
            "装配机械臂",
            (x, 3.20),
        )
        h.box(p + "/Foot", (0, 0, 0.083), (0.83, 0.76, 0.166), "concrete", collision=True)
        h.box(p + "/Column", (0, 0, 0.49), (0.38, 0.38, 0.67), "blue", collision=True)
        h.box(p + "/Mount", (0, 0, 0.829), (0.56, 0.55, 0.044), "zinc", collision=True)
        for j, dx in enumerate((-0.22, 0.22)):
            for k, dy in enumerate((-0.20, 0.20)):
                h.rod(p + f"/Bolt{j}{k}", (dx, dy, 0.842), (dx, dy, 0.87), 0.021, "graphite")
        model = UsdGeom.Xform.Define(h.stage, p + "/RM65")
        model.GetPrim().GetReferences().AddReference(h.parts["RM65"]["path"], h.parts["RM65"]["root"])
        model.AddTranslateOp().Set((0, 0, 0.852))
        model.AddRotateXOp().Set(-90.0)
        h.used["RM65"] = h.parts["RM65"]
    for i, x in enumerate((-6.15, -2.7, 1.75, 4.8)):
        p = h.group(f"Transfer/Pallet{i}", "随行载具和定位件", "装配工装", (x, 2.2))
        deck = h.top("ConveyorBelt_A05.usd", (0, 0, 0), [(0, 0), (0.13, 0), (-0.13, 0)])
        h.box(p + "/Carrier", (0, 0, deck + 0.027), (0.54, 0.43, 0.054), "graphite")
        h.rod(p + "/Workpiece", (0, 0, deck + 0.055), (0, 0, deck + 0.16), 0.118, "zinc")
    for i, x in enumerate(np.arange(-9.0, 8.1, 1.30)):
        dock(h, f"Guard/Rear{i}", (x, 4.9), "barrier_fence_metal_a02")
    for i, y in enumerate((1.85, 3.15, 4.45)):
        dock(h, f"Guard/West{i}", (-9.1, y), "barrier_fence_metal_a02", 90)
    for i, x in enumerate((-8.0, -3.0, 3.5, 8.2)):
        dock(h, f"Support/Bench{i}", (x, 7.1), "packing_table.usd")
    dock(h, "Handling/Jack", (9.1, 2.4), "palletJack_lowProfile_a01", -45)
    pallet_load(h, "Support/Incoming", (10.35, 4.1))
    pallet_load(h, "Support/Ready", (10.35, 5.68), 1)
    lines(h, 27, -4.75, -2.04, "ivory")


RECIPES = {
    "feihua_1f": feihua_ground,
    "feihua_2f": feihua_upper,
    "kemira": kemira,
    "jialihe_b": jialihe,
    "basf": basf_yard,
    "basf_clear": basf_yard,
    "lijia": lijia,
    "fuzhou": fuzhou,
    "pallet_warehouse": warehouse,
    "robot_assembly": assembly,
}
