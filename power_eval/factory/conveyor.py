"""NVIDIA 输送线套件，按原版锚点连接并检查可见几何的实际支承。"""

import itertools
import json
import re
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom

from power_eval.protocol import ROOT, digest

CONVEYOR_START_SPEC = ROOT / "assets/backgrounds/factory_conveyor_start.json"
CONVEYOR_CACHE = ROOT / "outputs/factory_nav_conveyor_kit"


def roller_line(parts):
    """按 NVIDIA level 0 滚筒起始段和直线段的原始 Anchorpoint 拼装。"""
    start_name = "ConveyorBelt_A08.usd"
    manifest = CONVEYOR_CACHE / "manifest.json"
    if not manifest.is_file():
        from scripts.nvidia_asset_cache import fetch

        fetch(CONVEYOR_START_SPEC, CONVEYOR_CACHE.resolve())
    start = json.loads(manifest.read_text())["parts"][start_name]
    expected = json.loads(CONVEYOR_START_SPEC.read_text())["source_sha256"][start_name]
    if start["source_sha256"] != expected or digest(start["path"]) != start["sha256"]:
        raise ValueError("滚筒起始段 A08 的资产版本不一致")
    parts[start_name] = start
    exit_xyz = np.array([8.64, -0.37, 0.0])
    rows = []
    for i, name in enumerate(
        (start_name, "ConveyorBelt_A05.usd", "ConveyorBelt_A05.usd")
    ):
        part = parts[name]
        source = Usd.Stage.Open(str(Path(part["path"]).resolve(strict=True)))
        anchor = source.GetPrimAtPath(part["root"] + "/Asset/Anchorpoint")
        if not anchor:
            raise ValueError("输送线模块缺少官方连接点 " + name)
        matrix = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(anchor))
        if not np.allclose(matrix[:3, :3], np.eye(3), atol=1.0e-5):
            raise ValueError("仅支持本工位的同向水平直线连接点")
        anchor_xyz = matrix[3, :3]
        # A08 的唯一连接点是出口。A05 的入口在资产根，出口在 Anchorpoint。
        origin = exit_xyz - anchor_xyz if i == 0 else exit_xyz
        exit_xyz = origin + anchor_xyz
        low, high = np.asarray(part["bounds"])
        center = (low + high) / 2
        placement = origin + [center[0], center[1], low[2]]
        rows.append(
            {
                "asset": name,
                "role": "START" if i == 0 else "STRAIGHT",
                "level": 0,
                "origin_m": origin.tolist(),
                "exit_m": exit_xyz.tolist(),
                "placement_m": placement.tolist(),
            }
        )
    return rows


def measure_roller_line(stage, floor_path="/World/Hall/Slab", line_path="/World/Hall/Sorting"):
    """锚点用于核对拼接，脚座及承载面高度取自可见网格，而非导航碰撞盒。"""
    cache = UsdGeom.XformCache()
    bounds = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"], False, True
    )
    floor = float(
        bounds.ComputeWorldBound(stage.GetPrimAtPath(floor_path))
        .ComputeAlignedRange()
        .GetMax()[2]
    )

    def vertices(prim):
        transform = np.asarray(cache.GetLocalToWorldTransform(prim)).T
        return (
            np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get()) @ transform[:3, :3].T
            + transform[:3, 3]
        )

    sections = []
    heights = []
    for i, model in enumerate(("A08", "A05", "A05")):
        path = f"{line_path}/Belt{i}/Model/Asset"
        prim = stage.GetPrimAtPath(path)
        children = list(Usd.PrimRange(prim, Usd.TraverseInstanceProxies()))
        frame = next(
            (c for c in children if c.GetName() == f"SM_ConveyorBelt_{model}_02"), None
        )
        if (
            not frame
            or UsdGeom.Imageable(frame).ComputeVisibility() == UsdGeom.Tokens.invisible
        ):
            raise ValueError(f"模块 {i} 缺少可见的 {model} 机架")
        surface = vertices(frame)
        feet = []
        for c in children:
            if not re.fullmatch(r"Foot_\d+", c.GetName()):
                continue
            center = np.asarray(
                bounds.ComputeWorldBound(c).ComputeAlignedRange().GetMidpoint()
            )[:2]
            # 官方脚部碰撞柱定位支脚；从同位置的可见框架网格独立量出脚板和立柱。
            neighborhood = surface[
                (np.abs(surface[:, :2] - center) < [0.15, 0.105]).all(axis=1)
            ]
            if not len(neighborhood) or neighborhood[:, 2].max() < floor + 0.70:
                raise ValueError(f"模块 {i} 没有从地面延伸到梁的可见立柱 {c.GetName()}")
            lo = float(neighborhood[:, 2].min())
            if abs(lo - floor) > 0.001:
                raise ValueError(f"模块 {i} 可见支脚离地 {lo - floor:.4f} m")
            feet.append(
                {
                    "x_m": float(center[0]),
                    "y_m": float(center[1]),
                    "floor_clearance_m": lo - floor,
                }
            )
        if len(feet) != (4 if i == 0 else 2):
            raise ValueError(f"模块 {i} 的支脚数不匹配")
        rollers = [
            vertices(c)
            for c in children
            if re.fullmatch(
                r"SM_ConveyorBelt_\w+_Roller\d+_\d+", c.GetName(), re.IGNORECASE
            )
        ]
        if not rollers:
            raise ValueError(f"模块 {i} 没有同层滚筒")
        z = [float(v[:, 2].max()) for v in rollers]
        heights.extend(z)
        origin = np.asarray(cache.GetLocalToWorldTransform(prim).ExtractTranslation())
        outlet = np.asarray(
            cache.GetLocalToWorldTransform(
                prim.GetChild("Anchorpoint")
            ).ExtractTranslation()
        )
        sections.append(
            {
                "asset": model,
                "entry_reference_m": origin.tolist(),
                "outlet_m": outlet.tolist(),
                "feet": feet,
                "roller_count": len(rollers),
                "deck_min_max_m": [min(z), max(z)],
                "roller_x_range_m": [
                    min(float(v[:, 0].min()) for v in rollers),
                    max(float(v[:, 0].max()) for v in rollers),
                ],
            }
        )
    seams = []
    for left, right in itertools.pairwise(sections):
        gap = float(
            np.linalg.norm(np.asarray(left["outlet_m"]) - right["entry_reference_m"])
        )
        roller_gap = right["roller_x_range_m"][0] - left["roller_x_range_m"][1]
        if gap > 0.0001 or not 0 <= roller_gap < 0.025:
            raise ValueError(f"官方接口或接缝滚筒间距异常 {gap:g} / {roller_gap:g} m")
        seams.append(
            {"anchor_separation_m": gap, "clear_gap_between_rollers_m": roller_gap}
        )
    if max(heights) - min(heights) > 0.0005:
        raise ValueError("输送线承载面有台阶")
    return {
        "floor_z_m": floor,
        "deck_min_max_m": [min(heights), max(heights)],
        "joints": seams,
        "sections": sections,
    }
