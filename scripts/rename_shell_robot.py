"""外壳版人形按实际部位命名；只写当前会话层，不覆盖源资产。"""
import hashlib
import json
import re
from pathlib import Path


LINK_NAMES = {
    'base_link': 'base_link', 'SJ': 'lift_top_link', 'XB': 'torso_link',
    'XBXJ': 'chest_camera_link', 'TB': 'head_yaw_link', 'TBFY': 'head_link',
    'YB': 'right_arm_base_link', 'ZB': 'left_arm_base_link',
}
JOINT_NAMES = {
    'root_joint': 'world_to_base_joint', 'tn__SJJOINT_qA': 'lift_joint',
    'tn__XBJOINT_qA': 'torso_pitch_joint',
    'tn__XBXJJOINT_pD': 'chest_camera_pitch_joint',
    'tn__TBJOINT_qA': 'head_yaw_joint', 'tn__TBFYJOINT_pD': 'head_pitch_joint',
    'tn__YBJOINT_qA': 'torso_to_right_arm_joint',
    'tn__ZBJOINT_qA': 'torso_to_left_arm_joint',
}
for letter, side in [('Y', 'right'), ('Z', 'left')]:
    for axis in range(1, 7):
        LINK_NAMES[f'{letter}{axis}'] = f'{side}_arm_{axis}_link'
        JOINT_NAMES[f'tn__{letter}{axis}JOINT_qA'] = f'{side}_arm_{axis}_joint'
    LINK_NAMES[f'{side}_gripper_base_link'] = f'{side}_gripper_link'
    JOINT_NAMES[f'{side}_gripper_right_2_joint'] = f'{side}_gripper_joint'
    JOINT_NAMES[f'{side}_arm_6_to_gripper_joint'] = f'{side}_arm_to_gripper_joint'
for number, location in [(1, 'front_left'), (2, 'rear_left'), (3, 'front_right'), (4, 'rear_right')]:
    LINK_NAMES[f'ZX{number}'] = f'caster_{location}_link'
    LINK_NAMES[f'CL{number}'] = f'{location}_wheel_link'
    JOINT_NAMES[f'tn__ZX{number}JOINT_aC'] = f'caster_{location}_joint'
    JOINT_NAMES[f'tn__CL{number}JOINT_aC'] = f'{location}_wheel_joint'


def make_plan(stage, root='/World/H012Preview'):
    from pxr import Usd, UsdPhysics
    rows = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            kind, names = 'link', LINK_NAMES
        elif prim.IsA(UsdPhysics.Joint):
            kind, names = 'joint', JOINT_NAMES
        else:
            continue
        old = prim.GetName(); new = names.get(old, old)
        assert re.fullmatch('[a-z][a-z0-9_]*', new), (kind, old, new)
        assert new.endswith('_'+kind), (kind, new)
        rows.append({'kind': kind, 'old_name': old, 'new_name': new, 'old_path': str(prim.GetPath())})
    # 先依照完整路径构造映射；重名网格子节点不能误当作刚体link重命名。
    paths = {r['old_path']: str(stage.GetPrimAtPath(r['old_path']).GetPath().GetParentPath().AppendChild(r['new_name'])) for r in rows}
    def path_map(path):
        parts = str(path).split('/')
        for i in range(len(parts)-1, 0, -1):
            prefix = '/'.join(parts[:i+1])
            if prefix in paths:
                # 每一级都使用原路径查询，避免父级改名后漏掉更深节点。
                parts[i] = paths[prefix].rsplit('/', 1)[-1]
        return '/'.join(parts)
    for row in rows:row['new_path'] = path_map(row['old_path'])
    assert len({r['new_name'] for r in rows}) == len(rows), 'link与joint名称须全局唯一'
    return {'root': root, 'rows': rows, 'names': {r['old_name']: r['new_name'] for r in rows},
            'paths': {r['old_path']: r['new_path'] for r in rows},
            'scope': '仅重命名已有结构，不新建底盘/升降固定关节或虚构刚体；保留49DOF'}


def remap_path(path, plan):
    """最长原路径前缀替换，覆盖材质、相机与关节属性路径。"""
    value = str(path)
    for old, new in sorted(plan['paths'].items(), key=lambda x: len(x[0]), reverse=True):
        if value == old or value.startswith(old+'/') or value.startswith(old+'.'):
            return new+value[len(old):]
    return value


def remap_data(value, plan):
    if isinstance(value, str):return plan['names'].get(value, remap_path(value, plan))
    if isinstance(value, dict):return {remap_data(k, plan): remap_data(v, plan) for k, v in value.items()}
    if isinstance(value, list):return [remap_data(v, plan) for v in value]
    if isinstance(value, tuple):return tuple(remap_data(v, plan) for v in value)
    return value


def signature(stage, plan, before=False, ignore_runtime=False):
    """对路径归一化后比几何、关节参数、材质、相机光学和关系，防止改名破坏装配。"""
    import numpy as np
    from pxr import Usd, UsdPhysics
    h = hashlib.sha256(); count = 0
    root = stage.GetPrimAtPath(plan['root'])
    for prim in sorted(Usd.PrimRange(root), key=lambda p: remap_path(p.GetPath(), plan) if before else str(p.GetPath())):
        p = remap_path(prim.GetPath(), plan) if before else str(prim.GetPath())
        h.update((p+'|'+prim.GetTypeName()).encode())
        for attr in sorted(prim.GetAttributes(), key=lambda a: a.GetName()):
            if ignore_runtime and (attr.GetName().startswith('state:') or (
                    prim.HasAPI(UsdPhysics.RigidBodyAPI) and (
                    attr.GetName().startswith('xformOp') or attr.GetName() in ('physics:velocity', 'physics:angularVelocity')))):
                continue
            value = attr.Get()
            if before and isinstance(value, str):value = remap_data(value, plan)
            array = np.asarray(value)
            h.update((attr.GetName()+'|'+str(attr.GetTypeName())).encode())
            h.update(array.tobytes() if array.dtype.kind not in 'OUS' else repr(value).encode())
            targets = [remap_path(t, plan) if before else str(t) for t in attr.GetConnections()]
            h.update(repr(targets).encode()); count += 1
        for rel in sorted(prim.GetRelationships(), key=lambda r: r.GetName()):
            targets = [remap_path(t, plan) if before else str(t) for t in rel.GetTargets()]
            h.update((rel.GetName()+'|'+repr(targets)).encode()); count += 1
    return {'sha256': h.hexdigest(), 'properties': count}


def apply_names(stage, plan):
    from pxr import Usd, UsdPhysics
    stage.SetEditTarget(stage.GetSessionLayer())
    before = signature(stage, plan, before=True)
    # USD的NamespaceEditor在强层作者化relocates并迁移已有session子节点，
    # 不能直接编辑源USD或只改displayName，否则PhysX名字/挂载引用不会同步。
    for row in sorted(plan['rows'], key=lambda r: len(r['old_path']), reverse=True):
        if row['old_name'] == row['new_name']:continue
        old = row['old_path']; new = old.rsplit('/', 1)[0]+'/'+row['new_name']
        editor = Usd.NamespaceEditor(stage)
        assert editor.MovePrimAtPath(old, new), (old, new)
        check = editor.CanApplyEdits(); assert check, str(check)
        assert editor.ApplyEdits(), (old, new)
    for prim in Usd.PrimRange(stage.GetPrimAtPath(plan['root'])):
        for attr in prim.GetAttributes():
            value = attr.Get()
            if isinstance(value, str) and value in plan['names'] and plan['names'][value] != value:
                attr.Set(plan['names'][value])
    after = signature(stage, plan)
    assert after == before, ('改名之外的属性发生变化', before, after)
    for row in plan['rows']:
        prim = stage.GetPrimAtPath(row['new_path']); assert prim, row
        if row['kind'] == 'joint':
            for rel in (UsdPhysics.Joint(prim).GetBody0Rel(), UsdPhysics.Joint(prim).GetBody1Rel()):
                assert all(stage.GetPrimAtPath(t) for t in rel.GetTargets()), str(prim.GetPath())
    return {'before': before, 'after': after, 'changed': sum(r['old_name'] != r['new_name'] for r in plan['rows'])}
