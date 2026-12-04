"""导出网页运动检查使用的独立凸包和 USD 配对过滤表。"""
import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np
import trimesh

from .articulation import glb_mesh_names, nearest_body, Z_TO_Y
from .collision_preview import collision_shapes, shape_mesh, write_scene


def compile_pairs(stage, parts):
    from pxr import UsdPhysics

    table = UsdPhysics.CollisionGroup.ComputeCollisionGroupTable(stage)
    queries = [UsdPhysics.CollisionGroup.Get(stage, path).GetCollidersCollectionAPI().ComputeMembershipQuery()
               for path in table.GetGroups()]
    ignored = set()
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.FilteredPairsAPI):
            for target in UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().GetTargets():
                ignored.add(frozenset((str(prim.GetPath()), str(target))))
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim)
            if joint.GetJointEnabledAttr().Get() and not joint.GetCollisionEnabledAttr().Get():
                targets = joint.GetBody0Rel().GetTargets() + joint.GetBody1Rel().GetTargets()
                if len(targets) == 2:
                    ignored.add(frozenset(nearest_body(stage, path) or str(path) for path in targets))
    endpoints = set().union(*ignored) if ignored else set()
    classes = {}
    for part in parts:
        aliases = {part["path"], part["origin"], part["body"]}
        groups = tuple(i for i, q in enumerate(queries)
                       if q.IsPathIncluded(part["path"]) or q.IsPathIncluded(part["origin"]))
        key = (part["body"], groups, tuple(sorted(endpoints & aliases)))
        part["classId"] = classes.setdefault(key, len(classes))
    allowed = []
    for a, b in combinations(classes, 2):
        if a[0] == b[0] or any(frozenset((x, y)) in ignored for x in a[2] for y in b[2]):
            continue
        if a[1] and b[1] and not any(table.IsCollisionEnabled(i, j) for i in a[1] for j in b[1]):
            continue
        allowed.append([classes[a], classes[b]])
    return allowed


def export_guard(source, model, output, root_path=None):
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.Open(str(source))
    root = stage.GetPrimAtPath(root_path) if root_path else stage.GetPseudoRoot()
    parts = []
    scene = trimesh.Scene()
    fallback_bodies = set()
    approximated = 0

    def add(prim, origin, body, mesh):
        # 每个零件单独取凸包，以保留连杆上各块凸包之间的空隙。
        if len(mesh.vertices) < 3:
            return False
        points = mesh.vertices
        centered = points - points.mean(axis=0)
        rank = np.linalg.matrix_rank(centered)
        if rank < 3:
            # 共面挡板也参与扫掠。仅在退化方向加 0.1 mm 半厚，避免凸包引擎丢弃薄面。
            normals = np.linalg.svd(centered, full_matrices=False)[2][rank:]
            for normal in normals:
                points = np.vstack((points + .0001 * normal, points - .0001 * normal))
        hull = trimesh.convex.convex_hull(points)
        path = str(prim.GetPath())
        scene.add_geometry(hull, node_name=path, geom_name=path)
        parts.append(dict(path=path, origin=origin, body=body))
        return True

    for prim, origin, body, approximation, mesh in collision_shapes(stage, root):
        if add(prim, origin, body, mesh) and prim.GetTypeName() == "Mesh" and approximation != "convexHull":
            approximated += 1
    covered = {p["body"] for p in parts}
    cache = UsdGeom.XformCache()
    view = np.eye(4)
    view[:3, :3] = UsdGeom.GetStageMetersPerUnit(stage) * (Z_TO_Y if UsdGeom.GetStageUpAxis(stage) == "Z" else np.eye(3))
    for path in glb_mesh_names(model).values():
        body = nearest_body(stage, path) or "__world__"
        if body in covered:
            continue
        prim = stage.GetPrimAtPath(path)
        mesh = shape_mesh(prim, "convexHull")
        if mesh is not None:
            mesh.apply_transform(view @ np.asarray(cache.GetLocalToWorldTransform(prim)).T)
            if add(prim, path, body, mesh):
                fallback_bodies.add(body)
    if not parts:
        return False
    allowed = compile_pairs(stage, parts)
    scene.metadata["guard"] = dict(
        parts={p["path"]: [p["body"], p["classId"]] for p in parts},
        allowed=allowed, fallbackBodies=len(fallback_bodies), convexApproximations=approximated,
    )
    write_scene(scene, output)
    return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("output", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("--root")
    args = parser.parse_args()
    print(json.dumps({"available": export_guard(args.source, args.model, args.output, args.root)}))
