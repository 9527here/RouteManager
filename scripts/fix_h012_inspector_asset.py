"""修复H012的碰撞过滤表达和底盘总凸包；不改机构、驱动或物性。"""
import argparse
import hashlib
import json
import shutil
from pathlib import Path


def apply(stage):
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from pxr import Usd, UsdGeom, UsdPhysics, Sdf, Vt
    robot = next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
    base = next((p for p in stage.Traverse() if p.GetName() == 'base_link' and p.HasAPI(UsdPhysics.RigidBodyAPI)), None)
    parts = 0
    if base:
        original = next(p for p in Usd.PrimRange(base) if p.GetName() == 'base_collision_mesh')
        mesh = UsdGeom.Mesh(original)
        points = np.asarray(mesh.GetPointsAttr().Get())
        assert np.all(np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3)
        faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        # STL导入会为法线拆分顶点；先按完全相同坐标焊接，才是CAD实际连通分件。
        points, remap = np.unique(points, axis=0, return_inverse=True)
        faces = remap[faces]
        edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
        _, labels = connected_components(coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])),
            shape=(len(points), len(points))), directed=False)
        ids = np.unique(labels[faces[:, 0]])
        assert len(ids) == 271, '只适用于本次已审计的H012底盘CAD'
        UsdPhysics.CollisionAPI(original).GetCollisionEnabledAttr().Set(False)
        for number, component in enumerate(ids):
            triangles = faces[labels[faces[:, 0]] == component]
            vertices, indices = np.unique(triangles, return_inverse=True)
            part = UsdGeom.Mesh.Define(stage, str(original.GetPath())+'/convex_parts/part_%03d' % number)
            part.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points[vertices].astype(np.float32)))
            part.CreateFaceVertexCountsAttr(Vt.IntArray([3]*len(triangles)))
            part.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices.astype(np.int32)))
            part.CreateVisibilityAttr('invisible')
            UsdPhysics.CollisionAPI.Apply(part.GetPrim()).CreateCollisionEnabledAttr(True)
            UsdPhysics.MeshCollisionAPI.Apply(part.GetPrim()).CreateApproximationAttr('convexHull')
        parts = len(ids)
    by_body = {}
    for shape in stage.Traverse():
        if not shape.HasAPI(UsdPhysics.CollisionAPI):
            continue
        owner = shape
        while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):
            owner = owner.GetParent()
        if owner:
            by_body.setdefault(str(owner.GetPath()), []).append(shape.GetPath())
    groups = {}
    for owner, shapes in by_body.items():
        # 碰撞组放在Physics分支，避免Inspector重建选中几何时删除正在使用的组。
        group = UsdPhysics.CollisionGroup.Define(stage, str(robot.GetPath())+'/Physics/CollisionGroups/'+stage.GetPrimAtPath(owner).GetName())
        group.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets(shapes)
        groups[owner] = group
    pairs = 0
    for owner, group in groups.items():
        prim = stage.GetPrimAtPath(owner)
        if prim.HasAPI(UsdPhysics.FilteredPairsAPI) and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            targets = UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().GetTargets()
            excluded = [groups[str(t)].GetPath() for t in targets if str(t) in groups]
            group.CreateFilteredGroupsRel().SetTargets(excluded)
        else:
            # 已统一为碰撞组的新版资产重建时，不能用空旧表清掉现有保护/排除。
            excluded = group.GetFilteredGroupsRel().GetTargets()
        pairs += len(excluded)
    legacy = 0
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.FilteredPairsAPI) and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            # 清除旧刚体对过滤；头部形状级过滤是精确保护的一部分，须单独保留。
            prim.RemoveAPI(UsdPhysics.FilteredPairsAPI)
            prim.RemoveProperty('physics:filteredPairs')
            legacy += 1
    robot.CreateAttribute('routeManager:inspectorCollisionRepair', Sdf.ValueTypeNames.String, custom=True).Set(
        '2026-11-18: existing body exclusions mirrored as CollisionGroups; base convex hull split into 271 CAD components')
    return {'base_cad_collision_parts': parts, 'collision_groups': len(groups),
        'existing_body_exclusions_mirrored': pairs, 'legacy_filter_apis_removed': legacy}


def protected_signature(stage):
    from pxr import UsdPhysics, UsdGeom
    rows = []
    for p in stage.Traverse():
        if not (p.HasAPI(UsdPhysics.RigidBodyAPI) or p.IsA(UsdPhysics.Joint) or p.IsA(UsdGeom.Camera)):
            continue
        rows.append([str(p.GetPath()), p.GetTypeName(), [s for s in p.GetAppliedSchemas() if 'FilteredPairs' not in s],
            [(a.GetName(), str(a.Get())) for a in p.GetAttributes()],
            [(r.GetName(), [str(t) for t in r.GetTargets()]) for r in p.GetRelationships() if r.GetName() != 'physics:filteredPairs']])
    return hashlib.sha256(json.dumps(rows, sort_keys=True).encode()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    assert a.source.resolve() != a.output.resolve()
    shutil.copytree(a.source, a.output, dirs_exist_ok=True)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'hide_ui': True, 'disable_viewport_updates': True,
        'extra_args': ['--/app/renderer/enabled=false']})
    try:
        from pxr import Usd
        reports = {}
        for name in ['humanoid_robot.usd', 'rm65_right_arm_gripper.usd']:
            file = a.output/name
            stage = Usd.Stage.Open(str(file.resolve()))
            before = protected_signature(stage)
            original_sha = hashlib.sha256(file.read_bytes()).hexdigest()
            reports[name] = apply(stage)
            assert protected_signature(stage) == before
            stage.GetRootLayer().Save()
            reports[name].update(source_sha256=original_sha, sha256=hashlib.sha256(file.read_bytes()).hexdigest(),
                mechanism_mass_drives_cameras_signature=before, protected_fields_unchanged=True)
        (a.output/'docs/inspector_build.json').write_text(json.dumps(reports, ensure_ascii=False, indent=2))
        print('INSPECTOR_ASSET_BUILT', json.dumps(reports, ensure_ascii=False), flush=True)
    finally:
        app.close()


if __name__ == '__main__':
    main()
