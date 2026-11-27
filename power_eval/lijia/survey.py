"""从完整礼嘉扫描提取隐藏的传感器与物理几何；高斯外观层始终直接引用原件。"""

import gzip
import json
import math
from itertools import pairwise

import msgpack
import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom, UsdPhysics, Vt
from scipy import ndimage
from scipy.spatial import cKDTree

from power_eval.factory_scans.sources import LIJIA_MESH, OUTPUT, inventory
from power_eval.protocol import atomic_json, digest

from . import DIRECTORY

SOURCE_HASH = "a1e235cdf92e5e97085bafee2f0bcd8c9e58f15fb29dffa2e42dabd2b5af4a77"
MESH_HASH = "b7aeb7c82205c31ca71cf5574816c1cbb2012023cb4278e57609b933ad6bb23d"
ORIGIN_XY = np.array([-27.91, -8.602])
INWARD_DEG = 94.0
# 一层的工作区域。框外仍渲染完整原始高斯。
BOUNDS = (-4.0, -47.0, 23.0, 11.0)
RES = 0.05
VOXEL = 0.10
FLOOR = "/World/Hall/Slab"
OBSTACLES = "/World/Hall/ScanSurfaces"


def read_cloud(path):
    arrays = {}
    with gzip.open(path, "rb") as stream:
        decoder = msgpack.Unpacker(stream, raw=False, max_buffer_size=2**31 - 1)
        if decoder.read_map_header() != 1 or decoder.unpack() != "nre_data":
            raise ValueError("不识别的 NuRec 数据根")
        for _ in range(decoder.read_map_header()):
            name = decoder.unpack()
            if name != "state_dict":
                decoder.skip()
                continue
            for _ in range(decoder.read_map_header()):
                key = decoder.unpack().rsplit(".", 1)[-1]
                if key in ("positions", "densities"):
                    arrays[key] = np.frombuffer(decoder.unpack(), "<f2")
                    if len(arrays) == 2:
                        break
                else:
                    decoder.skip()
            break
    points = arrays["positions"].reshape(-1, 3)
    alpha = arrays["densities"].reshape(-1)
    if len(points) != len(alpha):
        raise ValueError("高斯位置与不透明度数量不符")
    return points[alpha > -0.62].astype("f"), len(points)


def calibrate(points):
    sample = points[
        (points[:, 0] > -35)
        & (points[:, 0] < 14)
        & (points[:, 1] > -9.5)
        & (points[:, 1] < 7)
        & (points[:, 2] > -0.55)
        & (points[:, 2] < 0.15)
    ]
    cell = np.floor((sample[:, :2] - [-37, -12]) / 0.38).astype(int)
    key = cell[:, 1] * 180 + cell[:, 0]
    order = np.argsort(key)
    edges = np.r_[0, np.flatnonzero(np.diff(key[order])) + 1, len(key)]
    surface = np.array([np.median(sample[order[a:b]], 0) for a, b in pairwise(edges) if b - a >= 7])
    a = np.c_[surface[:, :2], np.ones(len(surface))]
    ok = np.ones(len(surface), bool)
    for _ in range(7):
        plane = np.linalg.lstsq(a[ok], surface[ok, 2], rcond=None)[0]
        err = surface[:, 2] - a @ plane
        median = np.median(err)
        ok = abs(err - median) < min(0.12, max(0.025, np.median(abs(err - median)) * 2.8))
    rms = float(np.sqrt(np.mean(err[ok] ** 2)))
    if ok.sum() < 1000 or rms > 0.045:
        raise ValueError("一层地面拟合未收敛")
    z = np.array([-plane[0], -plane[1], 1])
    z /= np.linalg.norm(z)
    yaw = math.radians(INWARD_DEG)
    x = np.array([math.cos(yaw), math.sin(yaw), 0])
    x -= z * np.dot(z, x)
    x /= np.linalg.norm(x)
    basis = np.column_stack((x, np.cross(z, x), z))
    origin = np.r_[ORIGIN_XY, np.dot(ORIGIN_XY, plane[:2]) + plane[2]]
    m = np.eye(4)
    m[:3, :3] = basis
    m[3, :3] = -origin @ basis
    return m, {
        "gaussian_floor_plane_z_ax_by_c": plane.tolist(),
        "floor_fit_cells": int(ok.sum()),
        "candidate_cells": len(ok),
        "fit_rms_m": rms,
        "map_origin_in_scan_m": origin.tolist(),
        "map_positive_x_heading_in_scan_deg": INWARD_DEG,
        "scan_to_map_row_matrix": m.tolist(),
    }


def occupancy_and_voxels(points):
    x0, y0, x1, y1 = BOUNDS
    width, height = round((x1 - x0) / VOXEL), round((y1 - y0) / VOXEL)
    nz = 37
    zlo = 0.075
    ij = np.floor((points[:, :2] - [x0, y0]) / VOXEL).astype("i")
    keep = (ij[:, 0] >= 0) & (ij[:, 0] < width) & (ij[:, 1] >= 0) & (ij[:, 1] < height)
    ix, iy = ij[keep].T
    z = points[keep, 2]
    pixel = iy * width + ix
    near = abs(z) < 0.12
    floor = np.bincount(pixel[near], minlength=width * height).reshape(height, width) > 0
    # 只在周围 0.3 m 内确有扫描地面支持时补小孔；未知区在地图中单独编码。
    support = ndimage.distance_transform_edt(~floor) * VOXEL <= 0.30
    iz = np.floor((z - zlo) / VOXEL).astype("i")
    standing = (iz >= 0) & (iz < nz) & (z > 0.13)
    indices = pixel[standing] * nz + iz[standing]
    counts = np.bincount(indices, minlength=width * height * nz).reshape(height, width, nz)
    strong = counts >= 2
    neighborhood = ndimage.uniform_filter(np.minimum(counts, 8).astype("f"), 3, mode="constant") * 27
    voxels = strong | ((counts > 0) & (neighborhood >= 6))
    voxels = ndimage.binary_closing(voxels, structure=ndimage.generate_binary_structure(3, 1)) | voxels
    # 从真实表面构建薄壳供 PhysX/raycast 使用，三维形状保留坡面和透空。
    from skimage.measure import marching_cubes

    vertices, tri, _, _ = marching_cubes(np.pad(voxels, 1).astype("f"), 0.5, allow_degenerate=False)
    vertices = (vertices[:, [1, 0, 2]] - 0.5) * VOXEL + [x0, y0, zlo]
    low_occ = voxels[:, :, :22].any(2)
    low_occ = ndimage.binary_dilation(low_occ, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]]))
    nav = np.where(low_occ, 0, np.where(support, 254, 205)).astype("B").repeat(2, 0).repeat(2, 1)
    return support, nav, vertices.astype("f"), tri.astype("i")


def supported_floor(mask):
    # 行内游程合并成矩形，共用同一静态地面刚体，降低平面三角形数量。
    left, bottom, *_ = BOUNDS
    enabled = {}
    rect = []
    for row, line in enumerate(np.vstack((mask, np.zeros((1, mask.shape[1]), bool)))):
        switches = np.flatnonzero(np.diff(np.r_[False, line, False].astype("i")))
        runs = set(zip(switches[::2], switches[1::2], strict=True))
        for span in list(enabled):
            if span not in runs:
                rect.append((*span, enabled.pop(span), row))
        for span in runs:
            enabled.setdefault(span, row)
    pts = []
    tris = []
    for a, b, c, d in rect:
        i = len(pts)
        x1, x2 = left + VOXEL * np.array([a, b])
        y1, y2 = bottom + VOXEL * np.array([c, d])
        pts.extend([(x1, y1, 0.0), (x2, y1, 0.0), (x2, y2, 0.0), (x1, y2, 0.0)])
        tris.extend([(i, i + 1, i + 2), (i, i + 2, i + 3)])
    return np.asarray(pts, "f"), np.asarray(tris, "i")


def overhead(matrix, points):
    source = Usd.Stage.Open(str(LIJIA_MESH.resolve(strict=True)))
    m = UsdGeom.Mesh.Get(source, "/root/lijia/lijia")
    counts = np.asarray(m.GetFaceVertexCountsAttr().Get())
    offset = np.cumsum(counts) - counts
    a = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(m.GetPrim())) @ matrix
    xyz = (np.asarray(m.GetPointsAttr().Get()) @ a[:3, :3] + a[3, :3]).astype("f")
    indices = np.asarray(m.GetFaceVertexIndicesAttr().Get())
    tri = np.concatenate(
        [
            np.column_stack(
                (
                    indices[offset[counts > j]],
                    indices[offset[counts > j] + j - 1],
                    indices[offset[counts > j] + j],
                )
            )
            for j in range(2, int(counts.max()))
        ]
    )
    vec = xyz[tri]
    center = vec.mean(1)
    good = (vec[:, :, 2].min(1) > 3.13) & (
        np.max(np.linalg.norm(vec - vec[:, [1, 2, 0]], axis=2), axis=1) < 3.0
    )
    ix = np.flatnonzero(good)
    tree = cKDTree(points[::3])
    dist = tree.query(center[ix], workers=4)[0]
    tri = tri[ix[dist < 0.28]]
    active, remap = np.unique(tri, return_inverse=True)
    return xyz[active], remap.reshape(-1, 3).astype("i")


def collision(stage, path, p, f):
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(p, dtype="f")))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(f, dtype="i").ravel()))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, "i")))
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateExtentAttr([p.min(0).tolist(), p.max(0).tolist()])
    mesh.MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")


def build(out=DIRECTORY):
    out = out.resolve()
    out.mkdir(exist_ok=True, parents=True)
    info = inventory("lijia")
    gauss = (OUTPUT / "lijia/source/gauss.usda").resolve()
    raw = gauss.with_name("model.nurec")
    if (
        digest(raw) != SOURCE_HASH
        or info["members"]["gauss.usda"]["sha256"] != digest(gauss)
        or digest(LIJIA_MESH) != MESH_HASH
    ):
        raise ValueError("礼嘉采集包与已核对的原件摘要不符")
    points, total = read_cloud(raw)
    m, fit = calibrate(points)
    points = (points @ m[:3, :3] + m[3, :3]).astype("f")
    support, grid, p, f = occupancy_and_voxels(points)
    fp, ff = supported_floor(support)
    hi, hf = overhead(m, points)
    obstacle_points = np.concatenate((p, hi))
    obstacle_tri = np.concatenate((f, hf + len(p)))
    stage = Usd.Stage.CreateNew(str(out / "survey_collision.usdc"))
    root = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, "Z")
    collision(stage, FLOOR, fp, ff)
    collision(stage, OBSTACLES, obstacle_points, obstacle_tri)
    stage.GetRootLayer().Save()
    np.savez_compressed(
        out / "metric_surfaces.npz",
        points=np.concatenate((fp, obstacle_points)),
        faces=np.concatenate((ff, obstacle_tri + len(fp))),
    )
    Image.fromarray(np.flipud(grid)).save(out / "survey_ground.pgm")
    coverage = {}
    for name, (x, y) in {
        "cab_01": (0.0, 0.0),
        "D3": (-0.22, 1.55),
        "H012_dock": (1.125, -0.025),
    }.items():
        region = points[
            (abs(points[:, 0] - x) < 0.38)
            & (abs(points[:, 1] - y) < 0.35)
            & (abs(points[:, 2]) < 0.12),
            2,
        ]
        if len(region) < 25:
            raise ValueError(f"{name} 的实扫地坪支持不足 {len(region)}")
        coverage[name] = {
            "samples": len(region),
            "observed_floor_median_z_m": float(np.median(region)),
            "p10_p90_z_m": np.percentile(region, [10, 90]).tolist(),
        }
    record = {
        **fit,
        "gaussian_file": str(raw),
        "entry_usd": str(gauss),
        "original_package": info["archive"],
        "gaussian_sha256": SOURCE_HASH,
        "original_gaussians": total,
        "companion_mesh": str(LIJIA_MESH.resolve()),
        "companion_sha256": MESH_HASH,
        "placement_support": coverage,
        "base_map_sha256": digest(out / "survey_ground.pgm"),
        "metric_surface_sha256": digest(out / "metric_surfaces.npz"),
        "voxel_size_m": VOXEL,
        "floor_support_interpolation_m": 0.30,
        "map_bounds_xy_m": list(BOUNDS),
        "collision_triangles": len(ff) + len(obstacle_tri),
    }
    atomic_json(out / "survey.json", record)
    return record


if __name__ == "__main__":
    print(json.dumps(build(), ensure_ascii=False, indent=2))
