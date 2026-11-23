"""补齐 H012 整机和独立右臂的臂部自碰撞配对。"""

import argparse
from collections import defaultdict
import hashlib
from itertools import combinations
import json
from pathlib import Path
import shutil

from fix_h012_arm_body_collision import signature


def arm_side(name):
    for side in ('left', 'right'):
        if name.startswith(f'{side}_gripper_') or any(
            name == f'{side}_arm_{axis}_link' for axis in range(1, 7)
        ):
            return side
    return None


def rigid_owner(prim):
    from pxr import UsdPhysics

    while prim and not prim.HasAPI(UsdPhysics.RigidBodyAPI):
        prim = prim.GetParent()
    return prim


def apply_policy(stage):
    from pxr import PhysxSchema, Sdf, Usd, UsdPhysics

    robot = next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
    root = next(p for p in Usd.PrimRange(robot) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    solver = PhysxSchema.PhysxArticulationAPI(root)
    assert solver.GetEnabledSelfCollisionsAttr().Get(), '交付基础模型须已开启整机自碰撞'

    groups = {
        p.GetPath(): UsdPhysics.CollisionGroup(p)
        for p in Usd.PrimRange(robot) if p.IsA(UsdPhysics.CollisionGroup)
    }
    membership = {
        path: group.GetCollidersCollectionAPI().ComputeMembershipQuery()
        for path, group in groups.items()
    }
    filters = {path: set(group.GetFilteredGroupsRel().GetTargets()) for path, group in groups.items()}
    body_groups = defaultdict(set)
    group_shapes = defaultdict(set)
    group_owners = defaultdict(set)
    shapes = {}
    bodies = {}
    for prim in Usd.PrimRange(robot, Usd.TraverseInstanceProxies()):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies[prim.GetName()] = prim
        collider = UsdPhysics.CollisionAPI(prim)
        if not collider or not collider.GetCollisionEnabledAttr().Get():
            continue
        owner = rigid_owner(prim)
        if not owner:
            continue
        path = prim.GetPath()
        enclosed = [key for key, query in membership.items() if query.IsPathIncluded(path)]
        assert len(enclosed) == 1, f'碰撞体须恰好属于一个组：{path}, {enclosed}'
        key = enclosed[0]
        body_groups[owner.GetName()].add(key)
        group_shapes[key].add(path)
        group_owners[key].add(owner.GetName())
        shapes[path] = key
    assert all(len(owners) == 1 for owners in group_owners.values()), group_owners
    original = {key: peers.copy() for key, peers in filters.items()}

    def groups_for_legacy_endpoint(prim):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return body_groups[prim.GetName()]
        path = prim.GetPath()
        key = shapes.get(path)
        if key is None and prim.HasAPI(UsdPhysics.CollisionAPI):
            # 已禁用的旧总网格仍可能被旧规则引用。
            assert not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get(), path
            return ()
        assert key is not None and group_shapes[key] == {path}, (
            f'形状级旧过滤不能扩展到同组的其它形状：{path}'
        )
        return (key,)

    old_specs = []
    for prim in Usd.PrimRange(robot):
        if not prim.HasAPI(UsdPhysics.FilteredPairsAPI):
            continue
        peers = UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().GetTargets()
        for peer in peers:
            for first in groups_for_legacy_endpoint(prim):
                for second in groups_for_legacy_endpoint(stage.GetPrimAtPath(peer)):
                    filters[first].add(second)
        old_specs.append(prim)

    existing = {key: peers.copy() for key, peers in filters.items()}
    connected = set()
    for prim in Usd.PrimRange(robot):
        if not prim.IsA(UsdPhysics.Joint):
            continue
        joint = UsdPhysics.Joint(prim)
        if not joint.GetJointEnabledAttr().Get() or joint.GetCollisionEnabledAttr().Get():
            continue
        targets = joint.GetBody0Rel().GetTargets() + joint.GetBody1Rel().GetTargets()
        if len(targets) == 2:
            connected.add(tuple(sorted(path.name for path in targets)))

    newly_enabled = defaultdict(list)
    protected_connections = []
    for first, second in combinations(sorted(body_groups), 2):
        side_a, side_b = arm_side(first), arm_side(second)
        if not side_a and not side_b:
            continue
        if (first, second) in connected:
            protected_connections.append([first, second])
            continue
        if side_a and side_a == side_b and all('_gripper_' in n for n in (first, second)):
            # CTAG 的滑块、铰链和手指闭环所需的内部配对继续沿用原规则。
            continue
        changed = False
        for a in body_groups[first]:
            for b in body_groups[second]:
                if 'BaseHeadSafetyOnly' in (a.name, b.name):
                    continue
                if b in existing[a] or a in existing[b]:
                    filters[a].discard(b)
                    filters[b].discard(a)
                    changed = True
        if changed:
            category = 'same_arm' if side_a == side_b else 'between_arms' if side_a and side_b else 'arm_to_body'
            newly_enabled[category].append([first, second])

    result = {
        'active_shape_count': len(shapes),
        'newly_enabled_by_category': dict(newly_enabled),
        'protected_joint_connections': protected_connections,
    }
    if not newly_enabled:
        # 独立右臂已采用非相邻自碰撞规则，保留其现有资产。
        result['policy_already_enabled'] = True
        return result

    for path, group in groups.items():
        if filters[path] != original[path]:
            group.CreateFilteredGroupsRel().SetTargets(sorted(filters[path], key=str))
    for prim in old_specs:
        prim.RemoveAPI(UsdPhysics.FilteredPairsAPI)
        prim.RemoveProperty('physics:filteredPairs')
    for name, owner in bodies.items():
        if not arm_side(name):
            continue
        # 原生驱动在硬接触时仍有亚毫米到约 1.8 mm 的几何压入。
        # 每个大臂连杆留 1.25 mm 静态间隙，指垫与外物接触仍采用原值。
        rest_offset = 0. if '_gripper_' in name else .00125
        for child in Usd.PrimRange(owner):
            if child.GetPath() in shapes and rigid_owner(child) == owner:
                collider = PhysxSchema.PhysxCollisionAPI.Apply(child)
                collider.CreateContactOffsetAttr(.0005 + rest_offset)
                collider.CreateRestOffsetAttr(rest_offset)

    before_iterations = [
        solver.GetSolverPositionIterationCountAttr().Get(),
        solver.GetSolverVelocityIterationCountAttr().Get(),
    ]
    new_iterations = [max(64, before_iterations[0]), max(4, before_iterations[1])]
    solver.CreateSolverPositionIterationCountAttr(new_iterations[0])
    solver.CreateSolverVelocityIterationCountAttr(new_iterations[1])
    robot.CreateAttribute('routeManager:armSelfCollisionPolicy', Sdf.ValueTypeNames.String).Set(
        '按活动关节和装配关系过滤。同臂非相邻活动部件、两臂之间、臂和机身之间启用碰撞。'
        '保留邻接关节安装界面、夹爪内部闭环及头部专用包络规则。'
    )
    result.update(converted_legacy_filter_prim_count=len(old_specs),
                  solver_iterations_before_and_after=[before_iterations, new_iterations],
                  arm_link_rest_offset_m=.00125, gripper_link_rest_offset_m=0.)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    shutil.copytree(args.source, args.output)

    from isaacsim import SimulationApp

    app = SimulationApp({'headless': True, 'hide_ui': True, 'disable_viewport_updates': True,
                         'extra_args': ['--/app/renderer/enabled=false', '--/crashreporter/url=']})
    try:
        from pxr import Usd

        report = {}
        for name in ('humanoid_robot.usd', 'rm65_right_arm_gripper.usd'):
            file = args.output / name
            original_hash = hashlib.sha256(file.read_bytes()).hexdigest()
            stage = Usd.Stage.Open(str(file.resolve()))
            original_signature = signature(stage)
            result = apply_policy(stage)
            assert signature(stage) == original_signature, '刚体物性、关节和相机属性发生意外变更'
            if not result.get('policy_already_enabled'):
                stage.GetRootLayer().Save()
            result.update(source_sha256=original_hash, sha256=hashlib.sha256(file.read_bytes()).hexdigest(),
                          protected_signature=original_signature)
            report[name] = result
        (args.output / 'docs/arm_self_collision_build.json').write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + '\n'
        )
        for name, result in report.items():
            print('SELF_COLLISION_BUILD', name, {
                key: len(pairs) for key, pairs in result['newly_enabled_by_category'].items()
            }, flush=True)
    finally:
        app.close()


if __name__ == '__main__':
    main()
