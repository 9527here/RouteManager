"""外壳人形相机按位置/真实型号命名；保留CAM编号和旧角色作接口别名。"""

import numpy as np


IDENTITIES = {
    'CAM-01': ('head_front_zed_x', '头部前视', 'ZED X'),
    'CAM-02': ('head_left_zed_x_one_s', '头部左环视', 'ZED X One S'),
    'CAM-03': ('head_right_zed_x_one_s', '头部右环视', 'ZED X One S'),
    'CAM-04': ('head_rear_zed_x_one_s', '头部后环视', 'ZED X One S'),
    'CAM-05': ('chest_gemini_335l', '胸部', 'Gemini 335L'),
    'CAM-06': ('left_wrist_d435', '左腕', 'D435'),
    'CAM-07': ('right_wrist_d435', '右腕', 'D435'),
}


def camera_state(stage, records):
    """用逻辑编号比较光学/变换，允许节点名称变化，不允许标定漂移。"""
    from pxr import UsdGeom
    result = {}
    for key, record in records.items():
        prim = stage.GetPrimAtPath(record['path'])
        assert prim.IsA(UsdGeom.Camera), record['path']
        values = {a.GetName(): repr(a.Get()) for a in prim.GetAttributes()
                  if not a.GetName().startswith(('routeManager:', 'xformOp', '_replicator:'))}
        result[key] = {'optics': values,
                       'local_matrix': np.asarray(UsdGeom.Xformable(prim).GetLocalTransformation()).tolist()}
    return result


def author_names(stage, records, rigs):
    """在Sensor/Articulation初始化前调用，防止旧图缓存改名前路径。"""
    from pxr import Usd, UsdGeom, Sdf
    stage.SetEditTarget(stage.GetSessionLayer())
    before = camera_state(stage, records)
    moves = []; groups = {}
    # 先改叶节点，再改各硬件相机组，NamespaceEditor同步现有关系及引用relocates。
    for key, record in records.items():
        rig_name, location, model = IDENTITIES[record['rig']]
        assert record['model'] == model, (key, record['model'], model)
        stream = record['stream']
        suffix = ('left_rgb' if stream == 'RGB' and record['rig'] == 'CAM-01' and 'CAM-01/RightRGB' in records
                  else 'right_rgb' if stream == 'RightRGB'
                  else 'depth' if stream == 'Depth' else 'rgb')
        name = rig_name + '_' + suffix + '_camera'
        old = record['path']; parent = old.rsplit('/', 1)[0]
        leaf_path = parent + '/' + name
        if old != leaf_path:
            editor = Usd.NamespaceEditor(stage)
            assert editor.MovePrimAtPath(old, leaf_path)
            allowed = editor.CanApplyEdits(); assert allowed, str(allowed)
            assert editor.ApplyEdits(), (old, leaf_path)
        new_parent = parent.rsplit('/', 1)[0] + '/' + rig_name
        groups[parent] = new_parent
        new = new_parent + '/' + name
        record.setdefault('legacy_paths', [])
        if old != new and old not in record['legacy_paths']:
            record['legacy_paths'].append(old)
        record.update(path=new, name=name, location=location)
        stream_label = ('左眼彩色' if suffix == 'left_rgb' else '右眼彩色'
                        if suffix == 'right_rgb' else '深度' if suffix == 'depth' else '彩色')
        record['display_name'] = location + ' ' + model + ' ' + stream_label + '相机'
        moves.append({'key': key, 'old_path': old, 'new_path': new, 'name': name,
                      'display_name': record['display_name']})
    for old, new in sorted(groups.items(), key=lambda row: len(row[0]), reverse=True):
        if old != new:
            editor = Usd.NamespaceEditor(stage)
            assert editor.MovePrimAtPath(old, new)
            allowed = editor.CanApplyEdits(); assert allowed, str(allowed)
            assert editor.ApplyEdits(), (old, new)
    for key, record in records.items():
        prim = stage.GetPrimAtPath(record['path']); assert prim.IsA(UsdGeom.Camera)
        prim.SetDisplayName(record['display_name'])
        measured = bool(record['optics'].get('measured', False))
        for field, value in [('cameraName', record['name']), ('location', record['location']),
                             ('model', record['model']),
                             ('intrinsicsSource', 'user_measured' if measured else 'nominal_fov_approximation')]:
            prim.CreateAttribute('routeManager:' + field, Sdf.ValueTypeNames.String, custom=True).Set(value)
        prim.CreateAttribute('routeManager:handEyeApplied', Sdf.ValueTypeNames.Bool, custom=True).Set(False)
        if measured:
            prim.CreateAttribute('routeManager:calibrationSourceSha256', Sdf.ValueTypeNames.String, custom=True).Set(record['optics']['source_sha256'])
    for id, rig in rigs.items():
        name, location, model = IDENTITIES[id]
        rig.update(name=name, display_name=location + ' ' + model, label=location)
        rig['streams'] = {stream: records[id + '/' + ('RGB' if stream == 'Depth' and id == 'CAM-01' else stream)]['path']
                          for stream in rig['streams']}
        parent = stage.GetPrimAtPath(records[id + '/RGB']['path']).GetParent()
        parent.SetDisplayName(rig['display_name'])
    root = stage.GetPrimAtPath('/World/H012Preview')
    root.GetRelationship('routeManager:cameras').SetTargets([r['path'] for r in records.values()])
    after = camera_state(stage, records)
    assert before == after, '相机改名不可改变光学参数或局部安装变换'
    return {'moves': moves, 'camera_count': len(records), 'hardware_camera_count': len(rigs),
            'camera_state_preserved': True, 'exported': False}


