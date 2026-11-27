"""以 USD 中的静态碰撞体制作地图，在运输姿态的膨胀栅格上规划直角通道。"""

import heapq
import json
import math
import zipfile

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import maximum_filter

from power_eval.protocol import atomic_json, digest


class Grid:
    def __init__(self, occupied, resolution, origin):
        self.occupied = occupied
        self.resolution = resolution
        self.origin = np.asarray(origin, dtype=float)

    def cell(self, xy):
        # 数组内部 y 从南向北递增。只在保存/读取 ROS 图像时翻转。
        col, row = np.floor((np.asarray(xy) - self.origin) / self.resolution).astype(int)
        if not (0 <= row < self.occupied.shape[0] and 0 <= col < self.occupied.shape[1]):
            raise ValueError(f"世界坐标超出导航地图 {xy}")
        return int(row), int(col)

    def center(self, cell):
        row, col = cell
        return self.origin + (np.array([col, row]) + 0.5) * self.resolution

    def blocked(self, half_xy):
        nx, ny = np.ceil(np.array(half_xy) / self.resolution).astype(int)
        return maximum_filter(self.occupied, size=(2 * ny + 1, 2 * nx + 1), mode="constant", cval=True)

    @classmethod
    def load(cls, directory):
        cfg = yaml.safe_load((directory / "map.yaml").read_text())
        return cls(
            np.flipud(np.asarray(Image.open(directory / cfg["image"]).convert("L")) < 220),
            cfg["resolution"],
            cfg["origin"][:2],
        )

    def plan(self, start, goal, blocked):
        a, b = self.cell(start), self.cell(goal)
        if blocked[a] or blocked[b]:
            raise ValueError(f"起点或目标未满足运输包络净空：{start} → {goal}")
        # 加小额换向代价避免里程相同的路径产生大量不必要的停轮、转舵。
        moves = ((-1, 0), (0, -1), (1, 0), (0, 1))

        def h(cell):
            return abs(cell[0] - b[0]) + abs(cell[1] - b[1])

        origin = (*a, -1)
        best = {origin: 0}
        prev = {}
        queue = [(h(a), h(a), 0, origin)]
        while queue:
            _, _, g, here = heapq.heappop(queue)
            if best[here] != g:
                continue
            r, c, last = here
            if (r, c) == b:
                chain = [here]
                while chain[-1] != origin:
                    chain.append(prev[chain[-1]])
                cells = [s[:2] for s in reversed(chain)]
                turns = [
                    cells[i]
                    for i in range(1, len(cells) - 1)
                    if (cells[i][0] - cells[i - 1][0], cells[i][1] - cells[i - 1][1])
                    != (cells[i + 1][0] - cells[i][0], cells[i + 1][1] - cells[i][1])
                ]
                return [list(start), *[self.center(t).tolist() for t in turns], list(goal)]
            for i, (dr, dc) in enumerate(moves):
                rr, cc = r + dr, c + dc
                if not (0 <= rr < blocked.shape[0] and 0 <= cc < blocked.shape[1]) or blocked[rr, cc]:
                    continue
                nxt = (rr, cc, i)
                cost = g + 1 + (8 if last not in (-1, i) else 0)
                if cost < best.get(nxt, math.inf):
                    prev[nxt] = here
                    best[nxt] = cost
                    distance = h(nxt)
                    heapq.heappush(queue, (cost + distance, distance, cost, nxt))
        raise ValueError(f"找不到可通行路线 {start} → {goal}")


def write_map(stage, out, bounds, robot_path, floor, z_band, resolution=0.05, *, survey_image=None, baked_roots=()):
    from pxr import Usd, UsdGeom, UsdPhysics

    left, bottom, right, top = bounds
    mask = np.zeros((round((top - bottom) / resolution), round((right - left) / resolution)), dtype=bool)
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), ["default", "proxy", "render", "guide"], False, True
    )
    shapes = []
    for prim in Usd.PrimRange(stage.GetDefaultPrim(), Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        if (
            path.startswith(robot_path + "/")
            or path == floor
            or any(path == r or path.startswith(r + "/") for r in baked_roots)
            or not prim.HasAPI(UsdPhysics.CollisionAPI)
        ):
            continue
        if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:
            continue
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        lo, hi = np.array(box.GetMin()), np.array(box.GetMax())
        if box.IsEmpty() or hi[2] < z_band[0] or lo[2] > z_band[1]:
            continue
        a = np.floor((lo[:2] - [left, bottom]) / resolution).astype(int)
        b = np.ceil((hi[:2] - [left, bottom]) / resolution).astype(int)
        a = np.clip(a, 0, mask.shape[::-1])
        b = np.clip(b, 0, mask.shape[::-1])
        mask[a[1] : b[1], a[0] : b[0]] = True
        shapes.append({"path": path, "min_m": lo.tolist(), "max_m": hi.tolist()})
    if survey_image is None:
        if not shapes or np.mean(mask) < 0.01 or np.mean(mask) > 0.7:
            raise ValueError("碰撞地图占用异常")
        image = np.where(np.flipud(mask), 0, 254).astype(np.uint8)
    else:
        # 实扫静态表面已按高度投影，单个大网格的 AABB 会封死整座厂房。
        with Image.open(survey_image) as background:
            image = np.asarray(background.convert("L")).copy()
        if image.shape != mask.shape or not np.isin(image, (0, 205, 254)).all():
            raise ValueError("实测底图尺寸或三态编码不符")
        image[np.flipud(mask)] = 0
        if not np.any(image == 254):
            raise ValueError("布置后没有可行驶地面")
    Image.fromarray(image).save(out / "map.pgm")
    (out / "map.yaml").write_text(
        yaml.safe_dump(
            {
                "image": "map.pgm",
                "mode": "trinary",
                "resolution": resolution,
                "origin": [left, bottom, 0.0],
                "negate": 0,
                "occupied_thresh": 0.65,
                "free_thresh": 0.196,
            },
            sort_keys=False,
        )
    )
    atomic_json(
        out / "map_geometry.json",
        {
            "method": "survey ground and occupied surfaces plus placed colliders" if survey_image else "authored collision world AABB projection",
            "height_band_m": z_band,
            "dimensions_px": [mask.shape[1], mask.shape[0]],
            "occupied_cells": int(np.sum(image == 0)),
            "unknown_cells": int(np.sum(image == 205)),
            "shapes": shapes,
        },
    )
    with zipfile.ZipFile(out / "ros_map.zip", "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for name in ("map.yaml", "map.pgm"):
            archive.write(out / name, name)
    manifest = json.loads((out / "scene.json").read_text())
    manifest["map_files"] = {f: digest(out / f) for f in ("map.pgm", "map.yaml")}
    atomic_json(out / "scene.json", manifest)
    return Grid(np.flipud(image != 254), resolution, (left, bottom))


def render_map(grid, out, goals, planned, trace=(), *, survey=False):
    """单独绘制带图例的路线图；PGM 不混入标记、起点或机器人。"""
    scale = 1.55
    rows, cols = grid.occupied.shape
    W, H = round(cols * scale), round(rows * scale)
    x0, y0 = 38, 85
    canvas = Image.new("RGB", (W + 2 * x0, H + 165), "#faf8f2")
    raw = np.where(
        np.flipud(grid.occupied)[:, :, None], np.array([69, 79, 81]), np.array([234, 234, 224])
    ).astype(np.uint8)
    if survey:
        unknown=np.asarray(Image.open(out.parent/"map.pgm"))==205
        raw[unknown]=[162,163,159]
    canvas.paste(Image.fromarray(raw).resize((W, H), Image.Resampling.NEAREST), (x0, y0))
    draw = ImageDraw.Draw(canvas)

    def font(size, bold=False):
        weight = "Medium" if bold else "Regular"
        return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-" + weight + ".ttc", size)

    def pixel(xy):
        x, y = (np.asarray(xy)[:2] - grid.origin) / grid.resolution
        return x0 + x * scale, y0 + (rows - y) * scale

    draw.text((x0, 9), "H012 工厂导航图", font=font(29, True), fill="#263337")
    draw.text(
        (x0, 52),
        f"map +Y ↑     {cols} × {rows} 栅格    ·    每格 {grid.resolution:.2f} m",
        font=font(15),
        fill="#516065",
    )
    for x in range(int(grid.origin[0]) + 2, int(grid.origin[0] + cols * grid.resolution), 4):
        xx, _ = pixel((x, 0))
        draw.text((xx - 9, y0 + H + 1), str(x), font=font(12), fill="#465456")
    for y in range(int(grid.origin[1]) + 2, int(grid.origin[1] + rows * grid.resolution), 4):
        _, yy = pixel((0, y))
        draw.text((5, yy - 8), str(y), font=font(12), fill="#465456")
    if planned:
        draw.line([pixel(p) for p in planned], fill="#c07b47", width=6, joint="curve")
    if len(trace) > 1:
        draw.line([pixel(p) for p in trace], fill="#27658b", width=3, joint="curve")
    for key, data in goals.items():
        x, y = pixel(data["xy_yaw_deg"])
        color = "#a34829" if key == "cabinet" else "#315967"
        draw.ellipse((x - 5, y - 5, x + 5, y + 5), fill=color, outline="white", width=2)
        text = data["name"]
        dx, dy = (-70, -31) if key == "cabinet" else (8, 6) if key == "approach" else (7, -28)
        draw.text(
            (x + dx, y + dy),
            text,
            font=font(16, True),
            fill=color,
            stroke_width=2,
            stroke_fill="#faf8f2",
        )
    yy = y0 + H + 34
    draw.text(
        (x0, yy),
        "深灰  设备 / 墙体" + ("    浅灰  未知" if survey else "")
        + ("         棕线  规划路径" if planned else "")
        + ("         蓝线  实测底盘轨迹" if len(trace) else ""),
        font=font(16),
        fill="#31434a",
    )
    bar = round(5 / grid.resolution * scale)
    draw.line((x0 + W - bar, yy + 6, x0 + W, yy + 6), fill="#24343a", width=3)
    draw.text((x0 + W - bar, yy + 9), "5 m", font=font(13), fill="#31434a")
    canvas.save(out)


def check_landmarks(stage, grid, goals):
    """用 PhysX 独立点查核对栅格原点、Y 轴方向和静态碰撞体。"""
    import carb
    import omni.physx
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy"], False, True)
    samples = []
    occupied_samples = [
        "/World/Hall/Storage/Bay0",
        "/World/Hall/Sorting/Belt1_Collision",
        "/World/PowerCabinet/BodyCollider",
        "/World/Hall/Shell/Collider0",
    ]
    bay = "/World/Hall/ProcessBay"
    if stage.GetPrimAtPath(bay+"/Switchgear"):
        occupied_samples.extend(bay + "/" + name for name in (
            "Switchgear/cabinet_003_Collision", "Switchgear/cabinet_011_Collision",
            "StainlessTank0_Collision", "AirCompressor_Collision", "PipeRack/Portal2/Pier1/Envelope",
        ))
        samples.extend([
            ("柜列中间通道", (1.54, -2.30, .85), False),
            ("对排横向入口", (3.31, .41, .85), False),
            ("柜后检修通道", (-.83, -4.8, .85), False),
        ])
    for path in occupied_samples:
        box = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
        center = np.asarray(box.GetMidpoint()).copy()
        center[2] = min(center[2], 1.0)
        samples.append((path, center, True))
    samples.extend((key, [*g["xy_yaw_deg"][:2], 0.8], False) for key, g in goals.items())
    query = omni.physx.get_physx_scene_query_interface()
    result = []
    for name, center, expected in samples:
        hits = []

        def visit(hit, found=hits):
            found.append(str(hit.collision))
            return True

        query.overlap_box(
            carb.Float3(0.009, 0.009, 0.009), carb.Float3(*center), carb.Float4(0, 0, 0, 1), visit, False
        )
        static = [p for p in hits if not p.startswith("/World/Carrier/")]
        cell = grid.cell(center[:2])
        if bool(grid.occupied[cell]) != expected or bool(static) != expected:
            raise RuntimeError(f"地图及 PhysX 点查结果不一致 {name} {cell} {static}")
        result.append(
            {
                "name": name,
                "xyz_m": list(center),
                "row_from_south_col": list(cell),
                "occupied": expected,
                "physics_hits": static,
            }
        )
    return result
