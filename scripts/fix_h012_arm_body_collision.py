"""补齐H012双臂/夹爪对躯干的碰撞，统一使用碰撞组，保留安装界面过滤。"""
import argparse
import hashlib
import json
import shutil
from pathlib import Path


def apply(stage):
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema, Sdf, Vt
    bodies = {p.GetName(): p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    groups = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.CollisionGroup)}
    torso = bodies['torso_link']
    original = next(p for p in Usd.PrimRange(torso) if p.GetName() == 'torso_collision_mesh')
    mesh = UsdGeom.Mesh(original)
    assert np.all(np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3)
    points, remap = np.unique(np.asarray(mesh.GetPointsAttr().Get()), axis=0, return_inverse=True)
    faces = remap[np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)]
    edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    _, labels = connected_components(coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])),
        shape=(len(points), len(points))), directed=False)
    components = np.unique(labels[faces[:, 0]])
    assert len(components) == 10, '只适用于当前已核对的H012躯干CAD'
    UsdPhysics.CollisionAPI(original).GetCollisionEnabledAttr().Set(False)
    shapes = []
    for i, component in enumerate(components):
        triangles = faces[labels[faces[:, 0]] == component]
        vertices, indices = np.unique(triangles, return_inverse=True)
        part = UsdGeom.Mesh.Define(stage, str(original.GetPath())+'/convex_parts/part_%02d' % i)
        part.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points[vertices].astype(np.float32)))
        part.CreateFaceVertexCountsAttr(Vt.IntArray([3]*len(triangles)))
        part.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices.astype(np.int32)))
        part.CreateVisibilityAttr('invisible')
        UsdPhysics.CollisionAPI.Apply(part.GetPrim()).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(part.GetPrim()).CreateApproximationAttr('convexHull')
        api = PhysxSchema.PhysxCollisionAPI.Apply(part.GetPrim())
        # 复用既有头/胸壳的0.5mm接触偏移，避免默认厘米级皮肤造成隔空阻挡。
        api.CreateContactOffsetAttr(.0005)
        api.CreateRestOffsetAttr(0.)
        shapes.append(part.GetPath())
    UsdPhysics.CollisionGroup(groups['torso_link']).GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([original.GetPath()]+shapes)
    moving = [name for name in bodies if any(
        (name.startswith(side+'_arm_') and name != side+'_arm_base_link') or name.startswith(side+'_gripper')
        for side in ['left', 'right'])]
    enabled = []
    protected_bodies = ['torso_link', 'base_link']
    for name in moving:
        for protected in protected_bodies:
            for first, second in [(groups[name], groups[protected]), (groups[protected], groups[name])]:
                relation = UsdPhysics.CollisionGroup(first).GetFilteredGroupsRel()
                relation.SetTargets([p for p in relation.GetTargets() if p != second.GetPath()])
            enabled.append([name, protected])
    robot = next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
    supports = [p.GetPath() for p in Usd.PrimRange(bodies['base_link'])
        if p.HasAPI(UsdPhysics.CollisionAPI) and '/HeadSafetyColliders/' in str(p.GetPath())]
    # 旧头部辅助包络只服务头部；手臂应碰真实CAD分件，避免被这些保守包络隔空挡住。
    proxy_group = UsdPhysics.CollisionGroup.Define(stage, str(robot.GetPath())+'/Physics/CollisionGroups/BaseHeadSafetyOnly')
    base_collection = UsdPhysics.CollisionGroup(groups['base_link']).GetCollidersCollectionAPI()
    original_base_mesh = next(p.GetPath() for p in Usd.PrimRange(bodies['base_link']) if p.GetName() == 'base_collision_mesh')
    includes = base_collection.GetIncludesRel().GetTargets()
    main_shapes = [p for p in includes if p.HasPrefix(original_base_mesh)]
    extra_shapes = [p for p in includes if p not in supports and p not in main_shapes]
    base_collection.GetIncludesRel().SetTargets(main_shapes)
    base_exclusions = list(UsdPhysics.CollisionGroup(groups['base_link']).GetFilteredGroupsRel().GetTargets())
    # 原头部形状规则排除大底盘网格、保留专用立柱包络；用互不重叠的组完整表达。
    UsdPhysics.CollisionGroup(groups['base_link']).CreateFilteredGroupsRel().SetTargets(
        base_exclusions+[groups[n].GetPath() for n in ['head_link', 'head_yaw_link']])
    proxy_group.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets(supports)
    proxy_group.CreateFilteredGroupsRel().SetTargets([group.GetPath() for name, group in groups.items()
        if name not in ['head_link', 'head_yaw_link']])
    membership = base_collection.ComputeMembershipQuery()
    assert not any(membership.IsPathIncluded(p) for p in supports), '每个碰撞形状只能属于一个碰撞组'
    if extra_shapes:
        extra_group = UsdPhysics.CollisionGroup.Define(stage, str(robot.GetPath())+'/Physics/CollisionGroups/BaseOtherShapes')
        extra_group.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets(extra_shapes)
        reverse = [group.GetPath() for group in groups.values()
            if groups['base_link'].GetPath() in UsdPhysics.CollisionGroup(group).GetFilteredGroupsRel().GetTargets()]
        extra_group.CreateFilteredGroupsRel().SetTargets(sorted(set(base_exclusions+reverse), key=str))
    legacy = {}
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.FilteredPairsAPI):
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                owner = prim
                while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):
                    owner = owner.GetParent()
                targets = UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().GetTargets()
                assert owner and owner.GetName() in ['head_link', 'head_yaw_link'] and targets == [original_base_mesh], '形状级过滤须先明确等价表达'
            legacy[str(prim.GetPath())] = [str(p) for p in UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().GetTargets()]
            # 嵌套刚体上的旧过滤仍会压过允许接触的碰撞组；只保留一套权威表达。
            prim.RemoveAPI(UsdPhysics.FilteredPairsAPI)
            prim.RemoveProperty('physics:filteredPairs')
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        owner = prim
        while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):
            owner = owner.GetParent()
        if owner and owner.GetName() in moving+['base_link'] and '/HeadSafetyColliders/' not in str(prim.GetPath()):
            api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            api.CreateContactOffsetAttr(.0005)
            api.CreateRestOffsetAttr(0.)
    robot.CreateAttribute('routeManager:bodyCollisionPolicy', Sdf.ValueTypeNames.String, custom=True).Set(
        '头部精确过滤已等价转换；双臂6连杆及夹爪对躯干和底盘/后立柱碰撞开启；旧头部辅助包络仅作用头部；肩座安装界面、夹爪内部及其它旧排除保持；CollisionGroups为唯一权威过滤')
    robot.GetAttribute('routeManager:headCollisionPolicy').Set(
        '原生头部碰撞与限位保持；双臂和夹爪对躯干/立柱碰撞已开启；肩座安装界面和夹爪内部过滤保持')
    root = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    solver = PhysxSchema.PhysxArticulationAPI(root)
    previous_iterations = [solver.GetSolverPositionIterationCountAttr().Get(), solver.GetSolverVelocityIterationCountAttr().Get()]
    # 新增臂-身体硬接触后提高数值求解精度，电机增益/力矩和物性保持原值。
    solver.CreateSolverPositionIterationCountAttr(64)
    solver.CreateSolverVelocityIterationCountAttr(4)
    return {'torso_cad_parts': len(components), 'enabled_pairs': enabled,
        'removed_legacy_filters': legacy, 'head_only_support_colliders': [str(p) for p in supports], 'contact_offset_m': .0005,
        'solver_iterations': {'before': previous_iterations, 'after': [64, 4]}}


def signature(stage):
    from pxr import UsdPhysics, UsdGeom
    rows = []
    for p in stage.Traverse():
        if not (p.HasAPI(UsdPhysics.RigidBodyAPI) or p.IsA(UsdPhysics.Joint) or p.IsA(UsdGeom.Camera)):
            continue
        rows.append([str(p.GetPath()), p.GetTypeName(),
            [s for s in p.GetAppliedSchemas() if 'FilteredPairs' not in s],
            [(a.GetName(), str(a.Get())) for a in p.GetAttributes() if a.GetName() not in [
                'physxArticulation:solverPositionIterationCount', 'physxArticulation:solverVelocityIterationCount']],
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
        file = a.output/'humanoid_robot.usd'
        stage = Usd.Stage.Open(str(file.resolve()))
        protected = signature(stage)
        report = apply(stage)
        assert signature(stage) == protected
        report['source_sha256'] = hashlib.sha256(file.read_bytes()).hexdigest()
        stage.GetRootLayer().Save()
        report.update(sha256=hashlib.sha256(file.read_bytes()).hexdigest(), protected_signature=protected,
            mechanism_mass_drives_limits_cameras_unchanged=True)
        (a.output/'docs/arm_body_collision_build.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
        print('ARM_BODY_ASSET_BUILT', len(report['enabled_pairs']), flush=True)
    finally:
        app.close()


if __name__ == '__main__':
    main()
