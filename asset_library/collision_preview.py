"""从启用的 USD 碰撞形状生成按刚体合并的网页叠加层。"""
import argparse
from collections import defaultdict
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
import trimesh

from .articulation import nearest_body, Z_TO_Y


def shape_mesh(prim, approximation):
    from pxr import UsdGeom

    kind = prim.GetTypeName()
    if kind == "Mesh":
        schema = UsdGeom.Mesh(prim)
        points = np.array(schema.GetPointsAttr().Get(), dtype=float)
        if len(points) < 3:
            return None
        if approximation == "convexHull" and len(points) > 3:
            from scipy.spatial import ConvexHull, QhullError
            try:
                hull = ConvexHull(points)
                faces = hull.simplices.copy()
                # Qhull 的单纯形顶点顺序不保证法线向外。
                a, b, c = (points[faces[:, i]] for i in range(3))
                inward = (np.cross(b - a, c - a) * hull.equations[:, :3]).sum(axis=1) < 0
                faces[inward] = faces[inward, ::-1]
                mesh = trimesh.Trimesh(vertices=points, faces=faces, process=False)
                mesh.remove_unreferenced_vertices()
                return mesh
            except QhullError:
                pass  # 共面时保留源面片。
        counts = np.asarray(schema.GetFaceVertexCountsAttr().Get(), dtype=int)
        indices = np.asarray(schema.GetFaceVertexIndicesAttr().Get(), dtype=int)
        if not len(counts) or counts.sum() != len(indices):
            return None
        starts = np.cumsum(counts) - counts
        valid = np.ones(len(counts), dtype=bool)
        valid[list(schema.GetHoleIndicesAttr().Get() or [])] = False
        faces = []
        for k in range(1, max(counts) - 1):
            start = starts[valid & (counts > k + 1)]
            faces.append(np.column_stack((indices[start], indices[start + k], indices[start + k + 1])))
        if not faces:
            return None
        return trimesh.Trimesh(vertices=points, faces=np.concatenate(faces), process=False)
    if kind == "Cube":
        return trimesh.creation.box(extents=[UsdGeom.Cube(prim).GetSizeAttr().Get()] * 3)
    if kind == "Sphere":
        return trimesh.creation.icosphere(subdivisions=2, radius=UsdGeom.Sphere(prim).GetRadiusAttr().Get())
    if kind not in {"Cylinder", "Capsule", "Cone"}:
        return None
    schema = getattr(UsdGeom, kind)(prim)
    radius, height = schema.GetRadiusAttr().Get(), schema.GetHeightAttr().Get()
    create = getattr(trimesh.creation, kind.lower())
    mesh = create(radius=radius, height=height)
    mesh.apply_translation(-mesh.bounds.mean(axis=0))
    axis = str(schema.GetAxisAttr().Get())
    if axis != "Z":
        mesh.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], [int(axis == "X"), int(axis == "Y"), 0]))
    return mesh


def collision_shapes(stage, root):
    from pxr import Usd, UsdGeom, UsdPhysics
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    to_view = np.eye(4)
    to_view[:3, :3] = meters * (Z_TO_Y if UsdGeom.GetStageUpAxis(stage) == "Z" else np.eye(3))
    cache = UsdGeom.XformCache()
    inherited = {}
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        collision = inherited.get(str(prim.GetParent().GetPath())) if not prim.IsPseudoRoot() else None
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            collision = None
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            enabled = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
            collision = (path, prim.GetAttribute("physics:approximation").Get() or "none") if enabled else None
        if collision is None:
            continue
        inherited[path] = collision
        origin, approximation = collision
        mesh = shape_mesh(prim, approximation)
        if mesh is None:
            continue
        mesh.apply_transform(to_view @ np.array(cache.GetLocalToWorldTransform(prim)).T)
        yield prim, origin, nearest_body(stage, prim.GetPath()) or "__world__", approximation, mesh


def write_scene(scene, output):
    with NamedTemporaryFile(dir=output.parent, suffix=".glb", delete=False) as stream:
        temp = Path(stream.name)
    try:
        scene.export(str(temp))
        os.replace(temp, output)
    finally:
        temp.unlink(missing_ok=True)


def export_colliders(source, output, root_path=None):
    from pxr import Usd
    stage = Usd.Stage.Open(str(source))
    root = stage.GetPrimAtPath(root_path) if root_path else stage.GetPseudoRoot()
    shapes = defaultdict(list)
    for _, _, body, _, mesh in collision_shapes(stage, root):
        shapes[body].append(mesh)
    if not shapes:
        return False
    scene = trimesh.Scene()
    for body, meshes in shapes.items():
        combined = trimesh.util.concatenate(meshes)
        scene.add_geometry(combined, node_name=body, geom_name=body)
    write_scene(scene, output)
    return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("output", type=Path)
    parser.add_argument("--root")
    args = parser.parse_args()
    print(json.dumps({"available": export_colliders(args.source, args.output, args.root)}))
