"""SimScene覆盖层与已有Kit场景的主线程适配；不启动/重置仿真。"""
import json
from pathlib import Path


def _checkpoint(executor):
    import numpy as np
    view = executor.articulation._physics_view
    if not view.check():
        raise RuntimeError('机器人物理视图无效，保持现场不变')
    methods = ['get_dof_positions', 'get_dof_velocities', 'get_root_transforms', 'get_root_velocities',
               'get_dof_position_targets', 'get_dof_velocity_targets', 'get_dof_stiffnesses',
               'get_dof_dampings', 'get_dof_max_forces', 'get_dof_max_velocities', 'get_dof_limits',
               'get_masses', 'get_inertias']
    return {name: np.asarray(getattr(view, name)()).copy() for name in methods}


def _verify(executor, before):
    import numpy as np
    view = executor.articulation._physics_view
    if not view.check():
        raise RuntimeError('附着后物理视图失效，禁止自动reset')
    same = {name: bool(np.array_equal(value, getattr(view, name)())) for name, value in before.items()}
    if not all(same.values()):
        raise RuntimeError('附着意外改变原生状态：' + str(same))
    return same


def inspect(executor):
    import numpy as np
    import omni.usd
    from pxr import UsdGeom
    stage = omni.usd.get_context().get_stage()
    saved = _checkpoint(executor)
    children = []
    cache = UsdGeom.BBoxCache(0, ['default', 'render', 'proxy'])
    for root in stage.GetPseudoRoot().GetChildren():
        for prim in (list(root.GetChildren()) if str(root.GetPath()) == '/World' else [root]):
            bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            children.append({'path': str(prim.GetPath()), 'type': prim.GetTypeName(),
                'bounds': None if bounds.IsEmpty() else {'min': list(bounds.GetMin()), 'max': list(bounds.GetMax())}})
    return {'stage_id': stage.GetRootLayer().identifier, 'pid': __import__('os').getpid(),
        'stage_session_id': stage.GetSessionLayer().identifier,
        'playing': executor.world.is_playing(), 'physics_dt': executor.world.get_physics_dt(),
        'meters_per_unit': UsdGeom.GetStageMetersPerUnit(stage), 'up_axis': str(UsdGeom.GetStageUpAxis(stage)),
        'robot_shapes': executor.articulation.num_shapes, 'finite_q': bool(np.isfinite(saved['get_dof_positions']).all()),
        'robot_view_valid': True, 'objects': children, 'owned': getattr(executor, '_simscene_attached', {}),
        'mode': 'attached_to_RouteManager', 'simulation_started': False}


def _paused(executor, expected_stage, expected_session=None):
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    if stage.GetRootLayer().identifier != expected_stage:
        raise RuntimeError('场景身份已改变，请重新检查当前场景')
    if expected_session is not None and stage.GetSessionLayer().identifier != expected_session:
        raise RuntimeError('场景已重新加载，请重新预览当前会话')
    if executor.world.is_playing() or any(getattr(executor, k, None) is not None for k in ('_motion', '_base_cmd', '_auto_pick')):
        raise RuntimeError('先停止任务并暂停当前场景，才能添加静态覆盖层')
    collector = getattr(executor, '_human_collection_runner', None)
    station = getattr(executor, '_l3_station', None)
    if (getattr(executor, '_workcell_human_executing', False) or
            (collector is not None and collector.recorder is not None) or
            (station is not None and (getattr(station, '_robot_busy', False) or
                                     getattr(station, 'queue', None) or station._approach_busy()))):
        raise RuntimeError('当前动作或采集尚未结束')
    return stage


def _activate_for_collection(executor):
    from scripts.genie_runtime import restore
    restore(executor)
    options = dict(getattr(executor, '_genie_ui_settings', {}))
    options['background_source'] = 'simscene'
    executor._genie_ui_settings = options


def attach(executor, scene_id, source, expected_stage, output, expected_session=None,
           metadata=None, activate_for_collection=False):
    import hashlib
    import numpy as np
    import omni.usd
    from pxr import Usd, Sdf, UsdGeom, UsdPhysics, UsdLux
    stage = _paused(executor, expected_stage, expected_session)
    before = _checkpoint(executor)
    source = Path(source).resolve()
    imported = Usd.Stage.Open(str(source))
    root = imported.GetDefaultPrim()
    if not root or UsdGeom.GetStageMetersPerUnit(imported) != 1 or UsdGeom.GetStageUpAxis(imported) != 'Z':
        raise RuntimeError('覆盖层必须有defaultPrim，且已归一化为Z-up米制')
    forbidden = []
    for prim in imported.Traverse():
        physical_schemas = any(x.startswith(('Physics', 'Physx', 'Newton')) for x in prim.GetAppliedSchemas())
        if (physical_schemas or prim.HasAPI(UsdPhysics.RigidBodyAPI) or prim.HasAPI(UsdPhysics.CollisionAPI)
                or prim.HasAPI(UsdPhysics.ArticulationRootAPI) or prim.IsA(UsdPhysics.Joint)
                or prim.IsA(UsdPhysics.Scene) or prim.IsA(UsdGeom.Camera)
                or (prim.HasAPI(UsdLux.LightAPI) and UsdLux.LightAPI(prim).GetIntensityAttr().Get())):
            forbidden.append(str(prim.GetPath()))
    if forbidden:
        raise RuntimeError('此附着入口仅接受无相机/物理/活跃光源的静态视觉层：' + str(forbidden[:10]))
    owned = getattr(executor, '_simscene_attached', {})
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    if scene_id in owned:
        if owned[scene_id]['source_sha256'] == digest:
            if activate_for_collection:
                _activate_for_collection(executor)
            return {'replayed': True, **owned[scene_id], 'state_preserved': _verify(executor, before)}
        raise RuntimeError('同名覆盖层已存在；请使用新的scene_id，不能原位覆盖现有资产')
    # 使用当前真实96形状的世界包络做保守布局检查，另保护整个人物巡检NavMesh范围。
    from valve_safety import ValveSafety
    import uuid
    safety = ValveSafety(executor, directory=Path(output) / ('geometry_' + scene_id + '_' + uuid.uuid4().hex[:8]))
    _, low, high = safety._shape_bounds(safety.poses, '当前几何反馈不可用')
    protected = [(shape['path'], low[i], high[i]) for i, shape in enumerate(safety.model.shapes)
                 if 'ground_plane' not in shape['path'].lower() and shape['type'] != 'Plane']
    cache = UsdGeom.BBoxCache(0, ['default', 'render', 'proxy'])
    nav = stage.GetPrimAtPath('/World/PeoplePatrol/NavMeshVolume')
    if nav:
        box = cache.ComputeWorldBound(nav).ComputeAlignedRange()
        protected.append((str(nav.GetPath()), np.array(box.GetMin()), np.array(box.GetMax())))
    for prim in root.GetChildren():
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            continue
        lo, hi = np.array(box.GetMin()), np.array(box.GetMax())
        for path, a, b in protected:
            if np.all(hi + .05 >= a) and np.all(b + .05 >= lo):
                raise RuntimeError('新资产包络侵入现有机器人/机构/巡检区域：' + str(prim.GetPath()) + ' / ' + path)
    namespace = '/World/SimScene/' + scene_id
    if stage.GetPrimAtPath(namespace):
        raise RuntimeError('目标命名空间已有对象，不能覆盖')
    layer = Sdf.Layer.CreateAnonymous('SimScene_' + scene_id + '.usda')
    stage.GetSessionLayer().subLayerPaths.append(layer.identifier)
    record = {'namespace': namespace, 'layer': layer.identifier, 'source': str(source), 'source_sha256': digest,
              'stage_session': stage.GetSessionLayer().identifier, 'metadata': metadata or {}}
    if metadata and metadata.get('object_specs'):
        record['randomization_targets'] = [
            {'object_id': name, 'namespace': namespace + '/' + name.replace('-', '_')}
            for name in metadata['object_specs']]
    executor._simscene_attached = {**owned, scene_id: record}
    try:
        with Usd.EditContext(stage, layer):
            UsdGeom.Xform.Define(stage, namespace).GetPrim().GetReferences().AddReference(str(source))
        checks = _verify(executor, before)
        if activate_for_collection:
            # 当前控制台选择 SimScene 后，收起同一批物体的 Genie 直接背景，避免重复显示。
            _activate_for_collection(executor)
    except Exception:
        # 只撤销本轮层；不自动重建物理、恢复运动或操作已有资产。
        layers = list(stage.GetSessionLayer().subLayerPaths)
        if layer.identifier in layers:
            layers.remove(layer.identifier)
            stage.GetSessionLayer().subLayerPaths = layers
        executor._simscene_attached = owned
        executor.world.pause()
        raise
    return {'attached': True, 'state_preserved': checks, 'layout_margin_reference_m': .05,
            'physics_added': False, 'camera_added': False, **record}


def remove(executor, scene_id, expected_stage, expected_session=None):
    import logging
    from pxr import Usd
    stage = _paused(executor, expected_stage, expected_session)
    before = _checkpoint(executor)
    owned = getattr(executor, '_simscene_attached', {})
    if scene_id not in owned:
        raise RuntimeError('只允许移除本入口记录的覆盖层')
    record = owned[scene_id]
    randomized = getattr(executor, '_collection_simscene_randomization', None)
    if randomized and randomized['stage'] == stage.GetRootLayer().identifier:
        with Usd.EditContext(stage, randomized['layer']):
            stage.RemovePrim(record['namespace'])
        randomized['baselines'] = {key: value for key, value in randomized['baselines'].items()
            if not (value['namespace'] == record['namespace'] or
                    value['namespace'].startswith(record['namespace'] + '/'))}
        randomized['last_episode'] = None
    genie = getattr(executor, '_genie_integration', None)
    if genie and (genie.get('last_episode') or {}).get('background_source') == 'simscene':
        genie['last_episode'] = None
    layers = list(stage.GetSessionLayer().subLayerPaths)
    layers.remove(record['layer'])
    stage.GetSessionLayer().subLayerPaths = layers
    # 已知旧Articulation对任意prim删除都会删view。只重绑定有效后端，不reset状态。
    executor.simulation_app.update()
    from valve_station import rebind_existing_views
    from physics_view_guard import acknowledge_rebuilt_view
    rebind_existing_views(executor)
    acknowledge_rebuilt_view(executor, logging.getLogger(__name__))
    checks = _verify(executor, before)
    executor._simscene_attached = {k: v for k, v in owned.items() if k != scene_id}
    if not executor._simscene_attached:
        options = dict(getattr(executor, '_genie_ui_settings', {}))
        if options.get('background_source') == 'simscene':
            options['layout'] = False
        executor._genie_ui_settings = options
    return {'removed': scene_id, 'state_preserved': checks, 'reset': False}


def episode_metadata(executor):
    """采集前读取 SimScene 版本、来源及实际世界变换。"""
    import numpy as np
    import hashlib
    import omni.usd
    from pxr import UsdGeom
    stage = omni.usd.get_context().get_stage()
    transforms = UsdGeom.XformCache()
    rows = []
    for scene_id, item in sorted(getattr(executor, '_simscene_attached', {}).items()):
        prim = stage.GetPrimAtPath(item['namespace'])
        if not prim or item.get('stage_session', stage.GetSessionLayer().identifier) != stage.GetSessionLayer().identifier:
            continue
        source = Path(item['source'])
        if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest() != item['source_sha256']:
            raise RuntimeError('SimScene 已附着背景源文件已变化，采集未启动：' + scene_id)
        targets = item.get('randomization_targets') or [{'object_id': None, 'namespace': item['namespace']}]
        rows.append({'scene_id': scene_id, 'namespace': item['namespace'], 'source': item['source'],
            'source_sha256': item['source_sha256'], 'metadata': item.get('metadata', {}),
            'objects': [{'object_id': target['object_id'], 'path': target['namespace'],
                         'world_matrix': np.asarray(transforms.GetLocalToWorldTransform(
                             stage.GetPrimAtPath(target['namespace']))).tolist()} for target in targets]})
    return {'schema_version': 'simscene_episode_v1', 'stage': stage.GetRootLayer().identifier,
            'scenes': rows, 'physics_added': False,
            'matrix_convention': 'USD/Gf 行向量：p_world = p_local @ world_matrix；最后一行为平移'}


def dispatch(executor, operation, arguments):
    functions = {'inspect': inspect, 'attach': attach, 'remove': remove}
    if operation == 'preview_genie':
        from scripts.genie_runtime import preview_attachment
        return preview_attachment(executor, **arguments)
    if operation not in functions:
        raise ValueError('未知附着操作')
    return functions[operation](executor, **arguments)
