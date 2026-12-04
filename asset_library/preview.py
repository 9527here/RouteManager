"""离线资产预览：只读 OpenUSD 文件，不接触 Kit、PhysX 或活动场景。

本模块运行于系统 Python 的 usd-core/trimesh 环境，不能在 Isaac 的启动脚本
顶层导入：Isaac 环境仍必须先创建 SimulationApp。这里的输出仅用于网页外观
预览，原文件、物理参数和世界变换均不写回。
"""
from __future__ import annotations

import json
import math
import os
import tempfile
from pathlib import Path

import numpy as np
import trimesh

from .thumbnail_materials import apply_usd_material
from PIL import Image

MAX_SOURCE_BYTES = 1024 * 1024 * 1024
MAX_TRIANGLES = 2_000_000
MAX_GEOMETRIES = 10_000
PREVIEW_VERSION = 1


def _atomic_bytes(destination: Path, data: bytes) -> None:
    with tempfile.NamedTemporaryFile(dir=destination.parent, delete=False) as stream:
        stream.write(data)
        name = stream.name
    os.replace(name, destination)


def simplify_dense_mesh(points, faces, maximum):
    """针对无 UV 的旧 CAD 网格合并相邻点，保留网格名和所属连杆。"""
    lowest = points.min(axis=0)
    extent = np.ptp(points, axis=0)
    longest = float(extent.max())
    if not math.isfinite(longest) or longest <= 0:
        raise ValueError("高密度网格没有有效尺寸")
    for resolution in (320, 240, 180, 130, 90, 64, 44, 30):
        bins = np.floor((points - lowest) / (longest / resolution)).astype(np.int64)
        width = resolution + 2
        keys = bins[:, 0] + width * (bins[:, 1] + width * bins[:, 2])
        _, first, inverse = np.unique(keys, return_index=True, return_inverse=True)
        merged = inverse[faces]
        merged = merged[(merged[:, 0] != merged[:, 1]) & (merged[:, 0] != merged[:, 2]) & (merged[:, 1] != merged[:, 2])]
        if not len(merged):
            break
        ordered = np.sort(merged, axis=1)
        n = len(first)
        _, unique = np.unique(ordered[:, 0] + n * (ordered[:, 1] + n * ordered[:, 2]), return_index=True)
        if len(unique) <= maximum:
            return points[first], merged[np.sort(unique)]
    raise ValueError("高密度网格无法在展示预算内保留有效面片")


def _usd_mesh(prim, dense_mesh_budget=None, material_cache=None):
    from pxr import UsdGeom
    usd_mesh = UsdGeom.Mesh(prim)
    points = np.asarray(usd_mesh.GetPointsAttr().Get(), dtype=float)
    counts = np.asarray(usd_mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int64)
    indices = np.asarray(usd_mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
    if points.ndim != 2 or points.shape[1] != 3 or not len(points):
        return None
    if np.any(indices < 0) or np.any(indices >= len(points)) or counts.sum() != len(indices):
        raise ValueError(f"网格索引损坏：{prim.GetPath()}")
    triangle_count = int(np.maximum(counts - 2, 0).sum())
    primvars = UsdGeom.PrimvarsAPI(prim)
    holes = set(usd_mesh.GetHoleIndicesAttr().Get() or [])
    reversed_winding = str(usd_mesh.GetOrientationAttr().Get()) == "leftHanded"
    if dense_mesh_budget and triangle_count > dense_mesh_budget:
        textured = any(primvars.GetPrimvar(name).HasValue() for name in ("st", "st0"))
        if not textured and not holes and np.all(counts == 3):
            faces = indices.reshape(-1, 3)
            if reversed_winding:
                faces = faces[:, [0, 2, 1]]
            points, faces = simplify_dense_mesh(points, faces, dense_mesh_budget)
            mesh = trimesh.Trimesh(vertices=points, faces=faces, process=False)
            apply_usd_material(mesh, prim, material_cache=material_cache)
            return mesh
    if triangle_count > MAX_TRIANGLES:
        raise ValueError(f"单个网格超过 {MAX_TRIANGLES:,} 个三角面，需先制作轻量展示版")
    # 按原多边形做扇形三角化，材质子集使用原多边形索引。
    repetitions = np.maximum(counts - 2, 0)
    if holes:
        repetitions[list(holes)] = 0
    polygon_ids = np.repeat(np.arange(len(counts)), repetitions)
    if not len(polygon_ids):
        return None
    starts = np.cumsum(counts) - counts
    first = starts[polygon_ids]
    fan_index = np.arange(len(first)) - np.repeat(np.cumsum(repetitions) - repetitions, repetitions)
    corners = np.column_stack((first, first + fan_index + 1, first + fan_index + 2))
    if reversed_winding:
        corners = corners[:, [0, 2, 1]]
    faces = indices[corners]
    uv = None
    pv = primvars.GetPrimvar("st")
    if not pv or not pv.HasValue():
        # Isaac 的原生人物以 st0 保存服装和皮肤的纹理坐标。
        pv = primvars.GetPrimvar("st0")
    if pv and pv.HasValue():
        try:
            values = np.asarray(pv.ComputeFlattened(), dtype=float)
            interpolation = str(pv.GetInterpolation())
            if values.ndim == 2 and values.shape[1] == 2:
                if interpolation == "faceVarying" and len(values) == len(indices):
                    points = points[faces].reshape(-1, 3)
                    uv = values[corners].reshape(-1, 2)
                    faces = np.arange(len(points)).reshape(-1, 3)
                elif interpolation in ("vertex", "varying") and len(values) == len(points):
                    uv = values
        except (ValueError, RuntimeError):
            pass
    mesh = trimesh.Trimesh(vertices=points, faces=faces, process=False)
    apply_usd_material(mesh, prim, uv, polygon_ids, material_cache)
    return mesh


def _usd_scene(source, root_prim=None, dense_mesh_budget=None):
    # 独立 usd-core 仅解算文件组合；不加载 Isaac 扩展或创建仿真器。
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.Open(str(source))
    if stage is None:
        raise ValueError("OpenUSD 无法读取该文件")
    units = float(UsdGeom.GetStageMetersPerUnit(stage))
    up_axis = str(UsdGeom.GetStageUpAxis(stage))
    if not math.isfinite(units) or units <= 0:
        raise ValueError("USD 的长度单位无效")
    xforms = UsdGeom.XformCache()
    scene = trimesh.Scene()
    material_cache = {}
    count = 0
    joint_count = 0
    if root_prim:
        root = stage.GetPrimAtPath(root_prim)
        if not root:
            raise ValueError(f"指定的预览主体不存在：{root_prim}")
        prims = Usd.PrimRange(root, Usd.TraverseInstanceProxies())
    else:
        prims = stage.Traverse(Usd.TraverseInstanceProxies())
    for prim in prims:
        if prim.GetTypeName().endswith("Joint"):
            joint_count += 1
        imageable = UsdGeom.Imageable(prim)
        if imageable and (imageable.ComputeVisibility() == "invisible" or imageable.ComputePurpose() == "guide"):
            continue
        if prim.IsA(UsdGeom.PointInstancer):
            # TraverseInstanceProxies 只覆盖 USD 原生实例；不能把点实例的原型原位
            # 显示一次就声称已经正确预览了整场景。
            raise ValueError("该资产含点实例散布，需先制作包含实例变换的轻量展示版")
        mesh = None
        if prim.IsA(UsdGeom.Mesh):
            mesh = _usd_mesh(prim, dense_mesh_budget=dense_mesh_budget, material_cache=material_cache)
        elif prim.IsA(UsdGeom.Cube):
            size = UsdGeom.Cube(prim).GetSizeAttr().Get()
            mesh = trimesh.creation.box(extents=[size] * 3)
        elif prim.IsA(UsdGeom.Sphere):
            mesh = trimesh.creation.icosphere(subdivisions=2, radius=UsdGeom.Sphere(prim).GetRadiusAttr().Get())
        elif prim.IsA(UsdGeom.Cylinder) or prim.IsA(UsdGeom.Cone) or prim.IsA(UsdGeom.Capsule):
            schema = (UsdGeom.Cylinder(prim) if prim.IsA(UsdGeom.Cylinder) else
                      UsdGeom.Cone(prim) if prim.IsA(UsdGeom.Cone) else UsdGeom.Capsule(prim))
            radius, height = schema.GetRadiusAttr().Get(), schema.GetHeightAttr().Get()
            if prim.IsA(UsdGeom.Cone):
                mesh = trimesh.creation.cone(radius=radius, height=height, sections=32)
                mesh.apply_translation([0, 0, -height / 2])
            elif prim.IsA(UsdGeom.Capsule):
                mesh = trimesh.creation.capsule(radius=radius, height=height, count=[16, 16])
            else:
                mesh = trimesh.creation.cylinder(radius=radius, height=height, sections=32)
            axis = str(schema.GetAxisAttr().Get())
            if axis == "X":
                mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
            elif axis == "Y":
                mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
        if mesh is None or not len(mesh.faces):
            continue
        if not prim.IsA(UsdGeom.Mesh):
            apply_usd_material(mesh, prim, material_cache=material_cache)
        count += len(mesh.faces)
        if count > MAX_TRIANGLES or len(scene.geometry) >= MAX_GEOMETRIES:
            raise ValueError("资产几何超过网页预览预算，请使用轻量展示版")
        transform = np.asarray(xforms.GetLocalToWorldTransform(prim), dtype=float).T
        mesh.apply_transform(transform)
        mesh.apply_scale(units)
        if not np.isfinite(mesh.vertices).all():
            raise ValueError(f"网格含非有限坐标：{prim.GetPath()}")
        scene.add_geometry(mesh, geom_name=str(prim.GetPath()), node_name=str(prim.GetPath()))
    if not scene.geometry:
        raise ValueError("资产中没有可显示的可见网格；高斯、体积及纯物理层需另制展示模型")
    source_bounds = np.asarray(scene.bounds)
    warnings = [str(error)[:500] for error in stage.GetCompositionErrors()][:12]
    # glTF 约定 Y-up；仅转换派生展示文件，不改源 USD 的坐标与单位。
    if up_axis == "Z":
        scene.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]))
    return scene, {"up_axis": up_axis, "joint_count": joint_count,
                   "default_prim": str(stage.GetDefaultPrim().GetPath()) if stage.GetDefaultPrim() else None,
                   "meters_per_unit": units, "source_bounds_m": source_bounds.tolist(),
                   "dimensions_m": (source_bounds[1] - source_bounds[0]).tolist(),
                   "preview_root_prim": str(root_prim) if root_prim else None,
                   "warnings": warnings,
                   "preview_note": (("预览仅包含选定主体，尺寸不含其他场景物体。" if root_prim else "") +
                                    ("高密度 CAD 面片已轻量化。" if dense_mesh_budget else "") +
                                    "材质为网页近似，物理与关节行为以原始 USD 为准。" +
                                    (f"部分资产引用未解析，当前预览可能不完整（{len(warnings)} 项）。" if warnings else ""))}


def _thumbnail(scene, destination):
    # 延迟加载离屏渲染依赖，碰撞体、参数提取等入口不需要创建图形上下文。
    from .studio_thumbnail import studio_image
    from .thumbnail_cache import write_thumbnail
    write_thumbnail(studio_image(scene), destination)


def generate_preview(source: Path, directory: Path, *, root_prim: str | None = None, dense_mesh_budget=None,
                     thumbnail_only=False, reuse_thumbnail=False) -> dict:
    """脚本调用也经过同一个限额子进程，任务完成即归还 VTK 和 USD 的内存。"""
    import subprocess
    import sys

    command = [sys.executable, "-m", "asset_library.preview_worker",
               str(Path(source).resolve()), str(Path(directory).resolve())]
    if root_prim:
        command.extend(["--root-prim", root_prim])
    if dense_mesh_budget:
        command.extend(["--dense-mesh-budget", str(dense_mesh_budget)])
    if thumbnail_only:
        command.append("--thumbnail-only")
    if reuse_thumbnail:
        command.append("--reuse-thumbnail")
    result = subprocess.run(command, cwd=Path(__file__).resolve().parents[1], capture_output=True, text=True, timeout=180)
    lines = result.stdout.strip().splitlines()
    payload = json.loads(lines[-1]) if lines and lines[-1].startswith("{") else {}
    if result.returncode == 75:
        raise BlockingIOError(payload.get("reason", "预览已暂缓"))
    if result.returncode or not payload:
        raise ValueError(payload.get("error", "预览子进程被终止或未返回结果"))
    return payload


def _generate_preview(source: Path, directory: Path, *, root_prim=None, dense_mesh_budget=None,
                      thumbnail_only=False, reuse_thumbnail=False) -> dict:
    """缩略图模式只渲染 PNG；完整预览可复用同版本已经生成的图片。"""
    source, directory = Path(source).resolve(strict=True), Path(directory)
    if not source.is_file():
        raise ValueError("资产入口不是文件")
    if source.stat().st_size > MAX_SOURCE_BYTES:
        raise ValueError("资产入口超过 1 GiB，请先制作轻量展示版")
    directory.mkdir(parents=True, exist_ok=True)
    suffix = source.suffix.lower()
    if suffix in (".usd", ".usda", ".usdc", ".usdz"):
        scene, metadata = _usd_scene(source, root_prim=root_prim, dense_mesh_budget=dense_mesh_budget)
    elif suffix in (".glb", ".gltf", ".obj", ".stl", ".ply"):
        scene = trimesh.load_scene(source, process=False)
        if not scene.geometry:
            raise ValueError("资产中没有可显示的网格")
        bounds = np.asarray(scene.bounds)
        gltf_units = suffix in (".glb", ".gltf")
        metadata = {"up_axis": "Y" if gltf_units else "unknown",
                    "joint_count": None, "meters_per_unit": 1.0 if gltf_units else None,
                    "source_bounds_m": bounds.tolist(), "dimensions_m": (bounds[1] - bounds[0]).tolist(),
                    "preview_note": ("glTF 约定米制 Y 轴向上；模型的真实尺度与物理属性仍以资产验收记录为准。" if gltf_units else
                                     "展示格式的尺寸沿用文件坐标；文件未声明单位，不能据此认定真实尺寸。")}
    else:
        raise ValueError(f"暂不支持 {suffix or '无扩展名'} 的三维预览")
    triangle_count = sum(len(scene.geometry[scene.graph[node][1]].faces) for node in scene.graph.nodes_geometry
                         if hasattr(scene.geometry[scene.graph[node][1]], "faces"))
    if triangle_count > MAX_TRIANGLES or len(scene.graph.nodes_geometry) > MAX_GEOMETRIES:
        raise ValueError("资产几何超过网页预览预算，请先制作轻量展示版")
    if triangle_count == 0 or not np.isfinite(scene.bounds).all():
        raise ValueError("资产不含有效的三角网格")
    thumbnail = directory / "thumbnail.png"
    from .thumbnail_cache import current_thumbnail
    if thumbnail_only or not (reuse_thumbnail and current_thumbnail(thumbnail)):
        _thumbnail(scene, thumbnail)
    if thumbnail_only:
        return {"triangle_count": triangle_count}
    _atomic_bytes(directory / "model.glb", scene.export(file_type="glb"))
    metadata.update({"preview_version": PREVIEW_VERSION, "source": str(source),
                     "source_size": source.stat().st_size, "source_mtime_ns": source.stat().st_mtime_ns,
                     "geometry_count": len(scene.geometry), "triangle_count": triangle_count,
                     "preview_up_axis": "Y", "model_bytes": (directory / "model.glb").stat().st_size})
    _atomic_bytes(directory / "metadata.json", (json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False) + "\n").encode())
    return metadata
