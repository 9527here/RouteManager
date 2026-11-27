"""从标准构件和设备搭建布局。启用的构建路径不读取扫描的几何、材质、照片或占用栅格。"""

import argparse
import fcntl
import json
import math
import os
import subprocess
import sys
from itertools import pairwise
from pathlib import Path

import numpy as np
from pxr import Tf, Usd, UsdGeom, UsdPhysics, UsdVol

from power_eval.factory.grid import write_map
from power_eval.protocol import ROOT, atomic_json, digest

from .assemble import assemble
from .designs import DESIGNS, LABELS
from .layout_assets import LAYOUTS, LIBRARY, fetch_handling, parts
from .layout_building import building
from .layout_model import FACTORY, Hall
from .layout_recipes import PLANS, RECIPES, electrical
from .sources import D3, POWER, SITES


def build(key):
    d = (LAYOUTS / key).resolve()
    d.mkdir(exist_ok=True, parents=True)
    LIBRARY.mkdir(exist_ok=True, parents=True)
    if not (LIBRARY / "daylight.hdr").is_file():
        import requests

        url = "https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/1k/kloofendal_48d_partly_cloudy_puresky_1k.hdr"
        response = requests.get(url, timeout=40)
        response.raise_for_status()
        if not response.content.startswith(b"#?RADIANCE"):
            raise ValueError("天空贴图格式错误")
        target = LIBRARY / "daylight.hdr.partial"
        target.write_bytes(response.content)
        target.replace(LIBRARY / "daylight.hdr")
    if key in DESIGNS and not (LIBRARY / "handling.json").exists():
        fetch_handling()
    (w, depth, height), kind, floor, eye, look, eye2, look2, hold, start, end, observation = PLANS[key]
    if kind == "yard" and not (LIBRARY / "yard_assets.json").is_file():
        from .yard_assets import obtain

        obtain()
    h = Hall(d, parts())
    building(h, w, depth, height, kind, floor, key)
    if key in RECIPES:
        RECIPES[key](h)
    else:
        electrical(h, key, w, depth, height)
    h.stage.GetRootLayer().Save()
    # 暂存处靠近端墙，按两柜共同的前面方向给检查相机留出空间。
    direction = 1 if hold[0] < 0 else -1
    yaw = 0.0 if direction == 1 else 180.0
    centers = [[hold[0], hold[1] - 0.78, 0.0], [hold[0], hold[1] + 0.78, 0.0]]
    camera = lambda e, t: {"eye": list(e), "target": list(t)}
    poses = {
        "asset_layout": True,
        "outdoor": kind in ("yard", "open"),
        "resolution": [960, 600],
        "views": {"overview": camera(eye, look), "aisle": camera(eye2, look2)},
        "staging": {"centers_m": centers, "yaw_deg": yaw, "temporary": True},
        "cabinets": camera((hold[0] + direction * 3.25, hold[1] - 0.28, 1.43), (*hold, 0.99)),
    }
    atomic_json(d / "views.json", poses)
    devices = assemble(key, d)
    record = {
        "id": key,
        "name": LABELS[key],
        "layout_type": "asset_only",
        "layout_observation": observation,
        "size_m": [w, depth, height],
        "size_basis": "仿真建模尺寸；用于表达现场所见的相对布局",
        "objects": h.items,
        "source_assets": h.used,
        "cabinets": devices,
        "references": DESIGNS[key]["sources"]
        if key in DESIGNS
        else [{"title": "当地原始 3DGS（人工对照）", "path": str(SITES[key][1].resolve())}],
        "sky": {
            "title": "Poly Haven · Kloofendal 48d Partly Cloudy (Pure Sky)",
            "license": "CC0",
            "url": "https://polyhaven.com/a/kloofendal_48d_partly_cloudy_puresky",
            "path": str((LIBRARY / "daylight.hdr").resolve()),
            "sha256": digest(LIBRARY / "daylight.hdr"),
        },
        "placement_checks": h.supports,
        "map_start_goal_m": [list(start), list(end)],
    }
    atomic_json(d / "assets.json", record)
    atomic_json(
        d / "scene.json",
        {
            "id": key,
            "editable_world": "world.usda",
            "floor": FACTORY + "/Ground/Foundation",
            "dimensions_m": [w, depth, height],
        },
    )
    return d


def validate(key, images=True):
    d = (LAYOUTS / key).resolve()
    rec = json.loads((d / "assets.json").read_text())
    w, depth = rec["size_m"][:2]
    stage = Usd.Stage.Open(str(d / "world.usda"))
    assert stage.GetDefaultPrim().GetPath() == "/World"
    actual_layers = [layer.realPath for layer in stage.GetUsedLayers() if layer.realPath]
    forbidden = (
        "factory_scan_restorations",
        "gauss.usda",
        "model.nurec",
        "mesh-model.usdz",
        "detail_surfaces",
        "/photographs/",
        "/appearance/",
        "/atlases/",
    )
    # 同时检查图像资产路径，防止照片被藏在一个普通 Mesh 的材质中。
    paths = set(actual_layers)
    for prim in Usd.PrimRange(stage.GetDefaultPrim(), Usd.TraverseInstanceProxies()):
        if prim.IsA(UsdVol.Volume):
            raise ValueError("搭建层出现体积 " + str(prim.GetPath()))
        if prim.IsA(UsdGeom.Camera) or prim.GetTypeName() in ("Shader", "DomeLight", "Mesh"):
            for attr in prim.GetAttributes():
                if str(attr.GetTypeName()) == "asset":
                    a = attr.Get()
                    if a and a.path:
                        paths.add(a.resolvedPath or a.path)
    matches = [p for p in paths if any(x in p.lower() for x in forbidden)]
    if matches:
        raise ValueError("布局引用了扫描的产物 " + str(matches[:2]))
    objects = []
    cache = UsdGeom.BBoxCache(0, ["default", "render"])
    for prim_name, src, n in (("D3", D3, 25), ("PowerCabinet", POWER, 11)):
        prim = stage.GetPrimAtPath("/World/" + prim_name)
        assert any(spec.layer.realPath == str(src.resolve()) for spec in prim.GetPrimStack())
        joints = [q for q in Usd.PrimRange(prim) if q.IsA(UsdPhysics.Joint)]
        assert len(joints) == n
        bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        assert abs(bounds.GetMin()[2]) < 0.003
        objects.append(
            {
                "node": prim_name,
                "joints": n,
                "bottom_z_m": bounds.GetMin()[2],
                "source": str(src.resolve()),
                "sha256": digest(src),
            }
        )
    for obj in rec["objects"]:
        assert stage.GetPrimAtPath(obj["prim"])
    assert not any(q.IsA(UsdPhysics.Joint) for q in Usd.PrimRange(stage.GetPrimAtPath(FACTORY)))
    floor = FACTORY + "/Ground/Foundation"
    grid = write_map(
        stage,
        d,
        [-w / 2, -depth / 2, w / 2, depth / 2],
        "/World/UnusedMobileRobot",
        floor,
        [0.12, 1.94],
    )
    pdf = POWER.parent / "runs/process_aisle_btn05/result.json"
    nav = json.loads(pdf.read_text())["navigation"]
    half = np.asarray(nav["transport_half_xy_m"])
    margin = float(nav["map_margin_m"])
    start, goal = rec["map_start_goal_m"]
    route = grid.plan(start, goal, grid.blocked(half + margin))
    # 对路径的每一小段复查膨胀地图，避免只验证拐点。
    solid = grid.blocked(half + margin)
    for a, b in pairwise(route):
        n = max(2, math.ceil(np.linalg.norm(np.subtract(b, a)) / 0.023))
        if any(solid[grid.cell(xy)] for xy in np.linspace(a, b, n)):
            raise ValueError("通道与碰撞体重叠")
    # 机位和柜位都是临时布置。另行规划到原动力柜前的观察点，并检查运输包络通行。
    poses = json.loads((d / "views.json").read_text())["staging"]
    cabinet_xy = np.asarray(poses["centers_m"][0])[:2]
    yaw = math.radians(poses["yaw_deg"])
    normal = np.array((math.cos(yaw), math.sin(yaw)))
    service = cabinet_xy + 1.62 * normal
    distant = max((start, goal), key=lambda p: np.linalg.norm(np.asarray(p) - service))
    service_route = grid.plan(distant, service.tolist(), solid)
    for a, b in pairwise(service_route):
        for p in np.linspace(a, b, max(2, math.ceil(np.linalg.norm(np.subtract(b, a)) / 0.024))):
            if solid[grid.cell(p)]:
                raise ValueError("柜前观察路线净空不足")
    shapes = json.loads((d / "map_geometry.json").read_text())["shapes"]
    machine = [r for r in shapes if r["path"].startswith(("/World/D3/", "/World/PowerCabinet/"))]
    obstacles = [r for r in shapes if r["path"].startswith(FACTORY + "/")]
    for c in machine:
        for ob in obstacles:
            overlap = np.minimum(c["max_m"], ob["max_m"]) - np.maximum(c["min_m"], ob["min_m"])
            if np.all(overlap > 0.005):
                raise ValueError("暂存柜与现有设备碰撞 " + ob["path"])
    proof = {
        "scene": key,
        "editable_parts": len(rec["objects"]),
        "new_asset_layout": True,
        "has_gaussian_volume_in_editable": False,
        "scan_geometry_and_photo_dependencies": matches,
        "checked_layer_and_texture_paths": len(paths),
        "independent_cabinets": objects,
        "layout_observation": rec["layout_observation"],
        "map": {
            "resolution_m": grid.resolution,
            "width": grid.occupied.shape[1],
            "height": grid.occupied.shape[0],
            "occupied_cells": int(grid.occupied.sum()),
            "sha256": digest(d / "map.pgm"),
        },
        "route": {
            "method": "二维栅格 A*",
            "waypoints_m": route,
            "length_m": round(sum(np.linalg.norm(np.subtract(a, b)) for a, b in pairwise(route)), 3),
            "fixed_heading_transport_half_xy_m": half.tolist(),
            "margin_m": margin,
            "footprint_source": str(pdf.resolve()),
        },
        "source_asset_types": len(rec["source_assets"]),
        "support_records": len(rec["placement_checks"]),
    }
    proof["route_to_temporary_cabinet"] = {
        "target": "原动力柜正面观察点",
        "standoff_from_center_m": 1.62,
        "waypoints_m": service_route,
        "length_m": round(
            sum(np.linalg.norm(np.subtract(b, a)) for a, b in pairwise(service_route)), 3
        ),
    }
    proof["cabinet_obstacle_overlaps"] = 0
    if key == "robot_assembly":
        from power_eval.factory.conveyor import measure_roller_line

        proof["conveyor_support"] = {
            line: measure_roller_line(stage, floor, FACTORY + "/Transfer/" + line)
            for line in ("LineWest", "LineEast")
        }
        deck = proof["conveyor_support"]["LineWest"]["deck_min_max_m"][1]
        datum = (
            cache.ComputeWorldBound(stage.GetPrimAtPath(FACTORY + "/Transfer/Positioning/Datum"))
            .ComputeAlignedRange()
            .GetMax()[2]
        )
        if abs(datum - deck) > 0.001:
            raise ValueError("定位台与滚筒承载面不齐平")
        proof["positioning_table_deck_error_m"] = abs(datum - deck)
    if images:
        from PIL import Image

        rendering = json.loads((d / "inspection/renders.json").read_text())
        proof["rendered_layers_sha256"] = {
            n: digest(d / n) for n in ("world.usda", "cabinets.usda", "environment.usda")
        }
        if proof["rendered_layers_sha256"] != rendering["layers_sha256"]:
            raise ValueError("当前 USD 与取景时的版本不一致")
        proof["cabinet_visibility"] = rendering["samples"]["cabinets"]["individual_hide_test"]
        shots = {}
        for name in ("overview", "aisle", "cabinets"):
            file = d / "inspection" / (name + ".jpg")
            im = np.asarray(Image.open(file).convert("RGB"))
            assert im.shape == (600, 960, 3) and im.std() > 15 and 18 < im.mean() < 244, (
                key,
                name,
                im.mean(),
                im.std(),
            )
            if digest(file) != rendering["samples"][name]["sha256"]:
                raise ValueError("原生画面摘要不一致 " + name)
            shots[name] = {
                "sha256": digest(file),
                "mean": round(im.mean(), 2),
                "std": round(im.std(), 2),
            }
        proof["native_views"] = shots
    atomic_json(d / ("validation.json" if images else "geometry_check.json"), proof)
    print(key, proof["editable_parts"], proof["route"]["length_m"], flush=True)
    return proof


def main():
    p = argparse.ArgumentParser()
    p.add_argument("action", choices=("build", "render", "audit", "all", "catalog"))
    p.add_argument("sites", nargs="*")
    a = p.parse_args()
    if a.action == "catalog":
        from .layout_catalog import publish

        publish()
        return
    failures = []
    for key in a.sites or LABELS:
        if key not in LABELS:
            p.error("未知场景 " + key)
        try:
            directory = LAYOUTS / key
            directory.mkdir(parents=True, exist_ok=True)
            with (directory / ".build.lock").open("a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                if a.action in ("build", "all"):
                    build(key)
                    validate(key, False)
                if a.action in ("render", "all"):
                    env = {
                        k: v
                        for k, v in os.environ.items()
                        if k not in ("VIRTUAL_ENV", "LD_LIBRARY_PATH", "PYTHONPATH", "DISPLAY")
                    }
                    isaac = os.environ.get(
                        "ISAAC_PYTHON", str(Path.home() / "micromamba/envs/isaacsim6.0/bin/python")
                    )
                    with (LAYOUTS / key / "render.log").open("a") as stream:
                        subprocess.run(
                            [isaac, "-um", "power_eval.factory_scans.render", key, "editable"],
                            cwd=ROOT,
                            env=env,
                            stdout=stream,
                            stderr=subprocess.STDOUT,
                            timeout=540,
                            check=True,
                        )
                if a.action in ("render", "all", "audit"):
                    validate(key, True)
        except (
            OSError,
            ValueError,
            RuntimeError,
            AssertionError,
            KeyError,
            Tf.ErrorException,
            subprocess.SubprocessError,
        ) as exc:
            import traceback

            traceback.print_exc()
            failures.append(key)
            print(key, repr(exc), flush=True)
    if failures:
        sys.exit("待修复 " + ", ".join(failures))
    if a.action == "all" and all((LAYOUTS / key / "validation.json").is_file() for key in LABELS):
        from .layout_catalog import publish

        publish()


if __name__ == "__main__":
    main()
