"""Genie 静态背景及视觉随机化；所有 USD/反馈操作只在现有仿真主线程。"""
import copy
import hashlib
import json
import math
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def _idle(executor):
    runner = getattr(executor, '_human_collection_runner', None)
    if (runner is not None and runner.recorder is not None or
            getattr(executor, '_workcell_human_executing', False) or
            getattr(executor, '_base_cmd', None) is not None or
            getattr(executor, '_motion', None) is not None or
            getattr(executor, '_auto_pick', None) is not None):
        raise RuntimeError('请先结束当前动作和采集')
    station = getattr(executor, '_l3_station', None)
    if station is not None and (getattr(station, '_robot_busy', False) or getattr(station, 'queue', None)
                               or getattr(station, '_legacy_job', None) or station._approach_busy()):
        raise RuntimeError('请先结束工作站动作')
    if executor.world.is_playing():
        raise RuntimeError('请先暂停仿真，再应用 Genie 场景或开始随机化采集')
    if getattr(executor, 'articulation', None) is None:
        raise RuntimeError('请先准备机器人工作站')
    import omni.usd
    from pxr import UsdGeom
    stage = omni.usd.get_context().get_stage()
    if UsdGeom.GetStageMetersPerUnit(stage) != 1. or UsdGeom.GetStageUpAxis(stage) != 'Z':
        raise RuntimeError('当前场景必须为米制 Z-up')
    return stage


def validate_plan(plan):
    """只接收带完整资产/生成来源的本地编译产物。"""
    if plan.get('schema_version') != 'genie_scene_plan_v1' or plan.get('physics_enabled') is not False:
        raise ValueError('不是受支持的 Genie 静态背景方案')
    rows = plan.get('objects')
    if not isinstance(rows, list) or not 1 <= len(rows) <= 6:
        raise ValueError('Genie 背景应含 1～6 个物体')
    if len(plan.get('bounds', [])) != len(rows):
        raise ValueError('背景物体缺少实际包络')
    for box in plan['bounds']:
        if (len(box['min']) != 3 or len(box['max']) != 3 or
                not all(math.isfinite(float(x)) for x in box['min'] + box['max']) or
                any(b <= a for a, b in zip(box['min'], box['max']))):
            raise ValueError('背景包络无效')
    source = Path(plan['scene_path']).resolve()
    if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest() != plan['scene_sha256']:
        raise ValueError('场景文件缺失或 hash 已变化，请重新生成')
    return source


def sample_light_values(seed, baselines, profile):
    """沿用 Genie 的正态比例，局部 RNG 不影响机器人/其它模块的随机数。"""
    import numpy as np
    rng = np.random.default_rng(int(seed))
    result = []
    for baseline in sorted(baselines, key=lambda x: x['path']):
        record = {'path': baseline['path']}
        for prop, rule in (('intensity', 'intensity_ratio'), ('temperature', 'temperature_ratio')):
            spec = profile[rule]
            ratio = float(np.clip(rng.normal(spec['mean'], spec['std']), spec['min'], spec['max']))
            record[prop] = float(baseline[prop]) * ratio
            record[prop + '_ratio'] = ratio
        result.append(record)
    return result


def _environment_light(path):
    # 指示灯是任务语义，机器人灯是传感器配置；不能混入环境域随机化。
    return not path.startswith(('/OmniKit_Viewport_LightRig', '/humanoid',
        '/World/L3Station', '/World/OperationPanel', '/World/PatrolCabinet',
        '/World/Cabinet', '/World/ValveStation'))


def _lights(stage):
    from pxr import UsdLux
    rows = []
    for prim in stage.Traverse():
        # 视口预览灯由 Kit 管理；其意见可能比任务层更强，不用于训练场景随机化。
        if not _environment_light(str(prim.GetPath())):
            continue
        if prim.HasAPI(UsdLux.LightAPI):
            light = UsdLux.LightAPI(prim)
            intensity = light.GetIntensityAttr().Get()
            if intensity is None or intensity <= 0:
                continue
            rows.append({'path': str(prim.GetPath()), 'intensity': float(intensity),
                         'temperature': float(light.GetColorTemperatureAttr().Get() or 6500.),
                         'enable_temperature': bool(light.GetEnableColorTemperatureAttr().Get())})
    return rows


def _protected(executor):
    import numpy as np
    import omni.usd
    from pxr import UsdGeom
    from scripts.valve_safety import ValveSafety
    safety = ValveSafety(executor, directory=Path(executor._workcell_output) / 'genie_geometry')
    _, low, high = safety._shape_bounds(safety.poses, '当前几何反馈不可用')
    rows = [(shape['path'], low[i], high[i]) for i, shape in enumerate(safety.model.shapes)
            if 'ground_plane' not in shape['path'].lower() and shape['type'] != 'Plane']
    root = np.asarray(executor.articulation._physics_view.get_root_transforms())[0, :3]
    # 工程参考背景隔离区；保守避开整机周围，不把当前姿态无重叠当成轨迹认证。
    rows.append(('robot_background_exclusion', root + [-1.4, -1.4, -1.], root + [1.4, 1.4, 2.5]))
    if getattr(executor, '_workcell_mode', None) == 'mobile':
        rows.append(('central_aisle', np.array([-1.3, -4.1, -1.]), np.array([1.3, 10.1, 3.])))
    stage = omni.usd.get_context().get_stage()
    nav = stage.GetPrimAtPath('/World/PeoplePatrol/NavMeshVolume')
    if nav:
        box = UsdGeom.BBoxCache(0, ['default', 'render', 'proxy']).ComputeWorldBound(nav).ComputeAlignedRange()
        rows.append(('people_patrol', np.array(box.GetMin()), np.array(box.GetMax())))
    return rows, root


def _overlap(lo, hi, protected, margin=.15):
    import numpy as np
    return next((name for name, a, b in protected if np.all(hi + margin >= a) and np.all(b + margin >= lo)), None)


def moved_bounds(box, origin, delta, yaw):
    """旋转现有包络并平移，保守覆盖新背景的真实网格。"""
    import itertools
    import numpy as np
    points = np.array(list(itertools.product(*zip(box['min'], box['max']))))
    rotation = np.array([[math.cos(yaw), -math.sin(yaw), 0.],
                         [math.sin(yaw), math.cos(yaw), 0.], [0., 0., 1.]])
    moved = (points - origin) @ rotation.T + origin + delta
    return moved.min(axis=0), moved.max(axis=0)


def _state(executor, stage):
    state = getattr(executor, '_genie_integration', None)
    if state is not None and state.get('stage') != stage.GetRootLayer().identifier:
        executor._genie_integration = None
        return None
    return state


def _strongest_owned_layer(stage, layer):
    layers = list(stage.GetSessionLayer().subLayerPaths)
    if layer.identifier in layers:
        layers.remove(layer.identifier)
    stage.GetSessionLayer().subLayerPaths = [layer.identifier, *layers]


def _plan_attachment(executor, plan_path):
    """只读预检和摆位，供 Genie 直接附着与 SimScene 场景方案共同使用。"""
    import numpy as np
    from pxr import Usd, UsdGeom, UsdLux, UsdPhysics, Gf
    stage = _idle(executor)
    plan = json.loads(Path(plan_path).read_text())
    source = validate_plan(plan)
    imported = Usd.Stage.Open(str(source))
    if (not imported or not imported.GetDefaultPrim() or UsdGeom.GetStageMetersPerUnit(imported) != 1.
            or UsdGeom.GetStageUpAxis(imported) != 'Z'):
        raise ValueError('背景层需要 defaultPrim、米制和 Z-up')
    for prim in imported.Traverse():
        if (any(x.startswith(('Physics', 'Physx', 'Newton')) for x in prim.GetAppliedSchemas())
                or prim.IsA(UsdPhysics.Joint) or prim.IsA(UsdPhysics.Scene)
                or prim.IsA(UsdGeom.Camera) or prim.HasAPI(UsdLux.LightAPI)):
            raise ValueError('背景层含非静态视觉内容：' + str(prim.GetPath()))
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render', 'proxy'])
    for i, expected in enumerate(plan['bounds']):
        prim = imported.GetPrimAtPath('/World/Objects/prop_' + str(i))
        if not prim:
            raise ValueError('场景缺少方案所列物体')
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        actual = np.r_[box.GetMin(), box.GetMax()]
        if box.IsEmpty() or not np.allclose(actual, expected['min'] + expected['max'], atol=1e-4, rtol=1e-5):
            raise ValueError('方案包络与 USD 实际网格不一致，请重新生成')
    protected, root = _protected(executor)
    boxes = plan['bounds']
    camera = stage.GetPrimAtPath('/OmniverseKit_Persp')
    frustum = UsdGeom.Camera(camera).GetCamera().frustum if camera and camera.IsA(UsdGeom.Camera) else None
    anchor = None
    # 给后续每回合的平移和旋转预留更大的包络，候选不合格则明确拒绝。
    for dx, dy in ((2.8, -2.), (-2.8, -2.), (2.8, 2.), (-2.8, 2.), (4., -3.), (-4., -3.)):
        candidate = np.array([root[0] + dx, root[1] + dy, 0.])
        admissible = True
        for box, row in zip(boxes, plan['objects']):
            position = np.array(row['position_m'])
            radius = math.hypot(max(abs(box['min'][0]-position[0]), abs(box['max'][0]-position[0])),
                                max(abs(box['min'][1]-position[1]), abs(box['max'][1]-position[1])))
            # 圆柱包络覆盖连续 yaw 扰动；逐物体检查，不把物体间的空白矩形当障碍。
            jitter = np.array(plan['layout_profile']['position_jitter_m'])
            lo = position + [-radius, -radius, box['min'][2]-position[2]] - jitter + candidate
            hi = position + [radius, radius, box['max'][2]-position[2]] + jitter + candidate
            center = Gf.Vec3d(*((np.array(box['min']) + np.array(box['max']))*.5 + candidate))
            if _overlap(lo, hi, protected) or (frustum is not None and not frustum.Intersects(center)):
                admissible = False
                break
        if admissible:
            anchor = candidate
            break
    if anchor is None:
        raise RuntimeError('当前相机视野内没有合格的背景隔离区，未修改场景；可先调整视角或减少物体数')
    return stage, plan, source, anchor, frustum is not None


def preview_attachment(executor, plan_path):
    stage, plan, source, anchor, checked = _plan_attachment(executor, plan_path)
    return {'expected_stage': stage.GetRootLayer().identifier,
            'expected_session': stage.GetSessionLayer().identifier,
            'anchor_m': anchor.tolist(), 'camera_frustum_checked': checked,
            'plan_path': str(Path(plan_path).resolve()), 'scene_sha256': plan['scene_sha256'],
            'physics_added': False, 'applied': False}


def apply(executor, plan_path):
    import numpy as np
    import uuid
    from pxr import Usd, UsdGeom, Sdf, Gf
    from scripts.simscene_live import _checkpoint, _verify
    stage, plan, source, anchor, frustum_checked = _plan_attachment(executor, plan_path)
    previous = _state(executor, stage)
    if previous and previous['active']:
        restore(executor)
    before = _checkpoint(executor)
    namespace = '/World/GenieBackground_' + uuid.uuid4().hex[:8]
    layer = Sdf.Layer.CreateAnonymous('RouteManager_Genie.usda')
    _strongest_owned_layer(stage, layer)
    try:
        with Usd.EditContext(stage, layer):
            wrapper = UsdGeom.Xform.Define(stage, namespace)
            wrapper.GetPrim().GetReferences().AddReference(str(source))
            wrapper.AddTranslateOp().Set(Gf.Vec3d(*anchor))
            wrapper.CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited)
        preserved = _verify(executor, before)
        props = []
        for i in range(len(plan['objects'])):
            path = namespace + '/Objects/prop_' + str(i)
            prim = stage.GetPrimAtPath(path)
            position = prim.GetAttribute('xformOp:translate').Get()
            orientation = prim.GetAttribute('xformOp:orient').Get()
            if not prim or position is None or orientation is None:
                raise RuntimeError('编译场景缺少可随机化的物体变换')
            props.append({'path': path, 'position_m': list(position),
                          'orientation_wxyz': [orientation.GetReal(), *orientation.GetImaginary()]})
        state = {'stage': stage.GetRootLayer().identifier, 'namespace': namespace, 'layer': layer,
                 'active': True, 'plan': plan, 'anchor_m': anchor.tolist(), 'props': props,
                 'light_baseline': _lights(stage), 'last_episode': None}
        executor._genie_integration = state
    except Exception:
        stage.GetSessionLayer().subLayerPaths.remove(layer.identifier)
        executor.world.pause()
        raise
    return {'applied': True, 'namespace': namespace, 'anchor_m': anchor.tolist(),
            'objects': len(props), 'physics_added': False, 'state_preserved': preserved,
            'camera_frustum_checked': frustum_checked,
            'plan_path': str(Path(plan_path).resolve())}


def prepare_episode(executor, seed, randomize_lights=True, randomize_layout=True):
    """回合开始前设置一次；记录开始后不再改变视觉参数。"""
    import numpy as np
    from pxr import Usd, UsdLux, Gf
    from scripts.simscene_live import _checkpoint, _verify
    stage = _idle(executor)
    if isinstance(seed, bool) or int(seed) != seed or not 0 <= int(seed) < 2**32:
        raise ValueError('随机种子应为 0～4294967295 的整数')
    if not randomize_lights and not randomize_layout:
        raise ValueError('至少选择一项随机化，或关闭随机化开关')
    config = json.loads((REPO / 'assets/genie/integration.json').read_text())
    state = _state(executor, stage)
    if not state or not state['active']:
        if randomize_layout:
            raise RuntimeError('请先生成并应用 Genie 背景，或关闭物体布局随机化')
        from pxr import Sdf
        layer = Sdf.Layer.CreateAnonymous('Genie_VisualRandomization.usda')
        _strongest_owned_layer(stage, layer)
        state = {'stage': stage.GetRootLayer().identifier, 'namespace': None, 'layer': layer,
                 'active': True, 'plan': None, 'anchor_m': [0., 0., 0.], 'props': [],
                 'light_baseline': _lights(stage), 'last_episode': None}
        executor._genie_integration = state
    before = _checkpoint(executor)
    rng = np.random.default_rng(int(seed))
    placements, placed_bounds = [], []
    if randomize_layout and not state['props']:
        raise RuntimeError('没有已应用的 Genie 背景物体')
    if randomize_layout:
        protected, _ = _protected(executor)
        profile = config['layout_profile']
        for i, prop in enumerate(state['props']):
            delta = rng.uniform(-np.array(profile['position_jitter_m']), profile['position_jitter_m'])
            yaw = float(rng.uniform(-profile['yaw_jitter_rad'], profile['yaw_jitter_rad']))
            position = np.array(prop['position_m']) + delta
            box = state['plan']['bounds'][i]
            local_lo, local_hi = moved_bounds(box, np.array(prop['position_m']), delta, yaw)
            lo = local_lo + state['anchor_m']
            hi = local_hi + state['anchor_m']
            overlap = _overlap(lo, hi, protected)
            if overlap:
                raise RuntimeError('当前机器人/机构进入背景隔离区：' + overlap)
            if _overlap(local_lo, local_hi, placed_bounds, margin=.02):
                raise RuntimeError('该种子使背景物体包络重叠，请更换种子或减少物体数')
            placed_bounds.append((prop['path'], local_lo, local_hi))
            q = Gf.Quatf(*prop['orientation_wxyz'])
            rotation = Gf.Quatf(float(math.cos(yaw/2)), Gf.Vec3f(0., 0., float(math.sin(yaw/2)))) * q
            placements.append({'path': prop['path'], 'position_m': position.tolist(),
                               'orientation_wxyz': [rotation.GetReal(), *rotation.GetImaginary()]})
    lights = sample_light_values(seed, state['light_baseline'], config['light_profile']) if randomize_lights else []
    if randomize_lights and not lights:
        raise RuntimeError('当前场景没有可随机化的已有光源')
    _strongest_owned_layer(stage, state['layer'])
    with Usd.EditContext(stage, state['layer']):
        # 关闭某类随机化时恢复其基线，防止上一回合的随机值残留且未入记录。
        for baseline in state['light_baseline'] if not randomize_lights else ():
            light = UsdLux.LightAPI(stage.GetPrimAtPath(baseline['path']))
            light.GetIntensityAttr().Set(baseline['intensity'])
            light.GetColorTemperatureAttr().Set(baseline['temperature'])
            light.GetEnableColorTemperatureAttr().Set(baseline['enable_temperature'])
        for baseline in state['props'] if not randomize_layout else ():
            prim = stage.GetPrimAtPath(baseline['path'])
            prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(*baseline['position_m']))
            prim.GetAttribute('xformOp:orient').Set(Gf.Quatf(*baseline['orientation_wxyz']))
        for item in lights:
            light = UsdLux.LightAPI(stage.GetPrimAtPath(item['path']))
            light.GetIntensityAttr().Set(item['intensity'])
            light.GetColorTemperatureAttr().Set(item['temperature'])
            light.GetEnableColorTemperatureAttr().Set(True)
        for item in placements:
            prim = stage.GetPrimAtPath(item['path'])
            prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(*item['position_m']))
            prim.GetAttribute('xformOp:orient').Set(Gf.Quatf(*item['orientation_wxyz']))
    for item in lights:
        light = UsdLux.LightAPI(stage.GetPrimAtPath(item['path']))
        for key, attr in (('intensity', light.GetIntensityAttr()), ('temperature', light.GetColorTemperatureAttr())):
            actual = float(attr.Get())
            if not math.isfinite(actual) or not math.isclose(actual, item[key], rel_tol=1e-6, abs_tol=1e-5):
                raise RuntimeError('光源参数写入后读回不匹配：' + item['path'] + '；请检查更强的会话层意见')
            item[key] = actual
    for item in placements:
        prim = stage.GetPrimAtPath(item['path'])
        actual_position = list(prim.GetAttribute('xformOp:translate').Get())
        actual_orientation = prim.GetAttribute('xformOp:orient').Get()
        actual_q = [actual_orientation.GetReal(), *actual_orientation.GetImaginary()]
        if not np.allclose(actual_position + actual_q, item['position_m'] + item['orientation_wxyz'], atol=1e-6, rtol=1e-6):
            raise RuntimeError('背景变换写入后读回不匹配：' + item['path'])
        item.update(position_m=actual_position, orientation_wxyz=actual_q)
    preserved = _verify(executor, before)
    plan = state['plan'] or {}
    actual_objects = []
    for prop in state['props']:
        prim = stage.GetPrimAtPath(prop['path'])
        q = prim.GetAttribute('xformOp:orient').Get()
        actual_objects.append({'path': prop['path'],
            'position_m': list(prim.GetAttribute('xformOp:translate').Get()),
            'orientation_wxyz': [q.GetReal(), *q.GetImaginary()]})
    record = {'schema_version': 'genie_episode_randomization_v1', 'seed': int(seed),
              'lights': lights, 'objects': placements, 'anchor_m': state['anchor_m'],
              'plan_path': plan.get('plan_path'), 'scene_sha256': plan.get('scene_sha256'),
              'asset_index_hash': plan.get('asset_index_hash'), 'source_files': plan.get('source_files'),
              'assets': [x['asset_id'] for x in plan.get('objects', [])],
              'generation_method': plan.get('generation_method'), 'docker': plan.get('docker'),
              'light_profile': config['light_profile'], 'layout_profile': config['layout_profile'],
              'physics_randomized': False, 'robot_state_preserved': preserved,
              'scope': 'visual_background_and_lighting', 'capture_time_verified': False,
              'object_frame': 'position/orientation 为 Genie 背景局部系；anchor_m 为该系世界平移',
              'randomize_lights': bool(randomize_lights), 'randomize_layout': bool(randomize_layout),
              'parameter_readback_verified': True,
              'actual_lights': _lights(stage), 'actual_objects': actual_objects,
              'light_baseline': copy.deepcopy(state['light_baseline'])}
    state['last_episode'] = copy.deepcopy(record)
    return record


def restore(executor):
    from pxr import Usd, UsdGeom, UsdLux
    from scripts.simscene_live import _checkpoint, _verify
    stage = _idle(executor)
    state = _state(executor, stage)
    if not state or not state['active']:
        return {'restored': False, 'message': '没有已应用的 Genie 变化'}
    before = _checkpoint(executor)
    _strongest_owned_layer(stage, state['layer'])
    with Usd.EditContext(stage, state['layer']):
        for item in state['light_baseline']:
            light = UsdLux.LightAPI(stage.GetPrimAtPath(item['path']))
            light.GetIntensityAttr().Set(item['intensity'])
            light.GetColorTemperatureAttr().Set(item['temperature'])
            light.GetEnableColorTemperatureAttr().Set(item['enable_temperature'])
        if state['namespace']:
            # 隐藏而非删除/停用 prim，避免触发旧 Articulation 的全局删除回调。
            UsdGeom.Imageable(stage.GetPrimAtPath(state['namespace'])).GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
    state['active'] = False
    state['last_episode'] = None
    return {'restored': True, 'state_preserved': _verify(executor, before)}


def episode_metadata(executor):
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    state = _state(executor, stage)
    if not state or not state['active']:
        return None
    plan = state.get('plan') or {}
    return copy.deepcopy(state.get('last_episode') or {
        'schema_version': 'genie_episode_randomization_v1', 'seed': plan.get('seed'),
        'plan_path': plan.get('plan_path'), 'scene_sha256': plan.get('scene_sha256'),
        'asset_index_hash': plan.get('asset_index_hash'), 'source_files': plan.get('source_files'),
        'assets': [x['asset_id'] for x in plan.get('objects', [])],
        'anchor_m': state['anchor_m'], 'generation_method': plan.get('generation_method'),
        'docker': plan.get('docker'), 'randomized_this_episode': False, 'physics_randomized': False})
