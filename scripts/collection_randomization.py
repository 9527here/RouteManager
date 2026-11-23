"""采集区的视觉随机化配置；物理操作延迟到采集主线程。"""
import copy
import json
from pathlib import Path

SOURCES = ('auto', 'genie', 'simscene')
SOURCE_LABELS = ('自动选择已有背景', 'Genie 已应用背景', 'SimScene 已附着背景')


def settings(executor):
    saved = getattr(executor, '_genie_ui_settings', {})
    result = dict({'enabled': False, 'seed': 42, 'lights': True, 'layout': False,
                 'background_source': 'auto', 'advance_seed': False},
                **saved)
    # 新界面默认处理成像背景，不沿用旧版把地面物体布局当域随机化的勾选。
    if not saved.get('view_version'):
        result.update(layout=False, background=True, visible_only=True,
                      camera_path='/OmniverseKit_Persp', view_version=1)
    if not saved.get('factory_version'):
        result.update(factory_enabled=True, factory_id='random', surface_materials=False, factory_version=1)
    if not saved.get('mesh_factory_version'):
        result.update(factory_enabled=True, factory_id='random', background=True,
                      surface_materials=False, mesh_factory_version=1)
    if saved.get('factory_variety_version',0)<2:
        result.update(surface_materials=True,floor_style='random',factory_variety_version=2)
    return result


def normalize(options):
    result = dict(options)
    seed = result.get('seed', 42)
    if isinstance(seed, bool):
        raise ValueError('随机种子应为 0～4294967295 的整数')
    try:
        parsed = int(str(seed).strip())
    except (TypeError, ValueError):
        raise ValueError('随机种子应为 0～4294967295 的整数') from None
    if not 0 <= parsed < 2**32:
        raise ValueError('随机种子应为 0～4294967295 的整数')
    result.update(seed=parsed, enabled=bool(result.get('enabled', False)),
                  lights=bool(result.get('lights', True)), layout=bool(result.get('layout', False)),
                  advance_seed=bool(result.get('advance_seed', False)))
    if result.get('background_source', 'auto') not in SOURCES:
        raise ValueError('请选择已有背景来源')
    result.setdefault('background_source', 'auto')
    result['background'] = bool(result.get('background', False))
    result['visible_only'] = bool(result.get('visible_only', False))
    result['factory_enabled'] = bool(result.get('factory_enabled', False))
    result['surface_materials'] = bool(result.get('surface_materials', False))
    result.setdefault('floor_style','random')
    if result['floor_style'] not in ('random','concrete','epoxy','tiles','marked'):
        raise ValueError('请选择支持的地面材质')
    if result['factory_enabled']:
        from scripts.factory_backgrounds import select_scene
        select_scene(result['seed'], result.get('factory_id', 'random'))
    if result.get('camera_path') and not result['camera_path'].startswith('/'):
        raise ValueError('相机路径应为场景内的绝对 prim 路径')
    if result['enabled'] and not (result['lights'] or result['layout'] or result['background'] or result['surface_materials']):
        raise ValueError('请至少选择光照或背景随机化')
    return result


def background_source(executor, options):
    if not options.get('layout'):
        return 'none'
    source = options.get('background_source', 'auto')
    genie = getattr(executor, '_genie_integration', None) or {}
    has_genie = bool(genie.get('active') and genie.get('props'))
    has_simscene = bool(getattr(executor, '_simscene_attached', None))
    if source == 'auto':
        source = 'genie' if has_genie else 'simscene' if has_simscene else 'none'
    if source == 'genie' and has_genie or source == 'simscene' and has_simscene:
        return source
    raise ValueError('没有所选来源的背景；请先应用背景，或仅勾选光照')


def validate_before_capture(executor, options):
    options = normalize(options)
    if options['enabled']:
        background_source(executor, options)
        if executor.world.is_playing():
            raise RuntimeError('视觉随机化需要先停稳并暂停；本次采集未启动')
    else:
        view = getattr(executor, '_collection_view_randomization', None) or {}
        record = view.get('last_record') or {}
        if record.get('factory_background'):
            import omni.usd
            from scripts.view_randomization import camera_info, same_camera
            actual = camera_info(omni.usd.get_context().get_stage(), options.get('camera_path') or record['camera']['path'])
            if not same_camera(record['camera'], actual):
                raise RuntimeError('采集视角已改变，请重新预览工厂背景以刷新裁剪，再开始采集')
    return options


def advance_seed(executor, options):
    """一次请求成功提交后推进下一次种子；当前请求仍使用快照值。"""
    if options.get('enabled') and options.get('advance_seed'):
        current = settings(executor)
        current['seed'] = (options['seed'] + 1) % 2**32
        executor._genie_ui_settings = current


def prepare_episode(executor, options):
    from scripts import genie_runtime
    options = validate_before_capture(executor, options)
    if options.get('visible_only') or options.get('background'):
        from scripts.view_randomization import apply
        record = apply(executor, options)
        record.update(randomized_this_episode=True, requested_options=copy.deepcopy(options))
        return record
    source = background_source(executor, options)
    if source != 'simscene':
        record = genie_runtime.prepare_episode(executor, options['seed'],
                    randomize_lights=options['lights'], randomize_layout=source == 'genie')
        record['background_source'] = source
        record['requested_options'] = copy.deepcopy(options)
    else:
        record = _prepare_simscene(executor, options)
    record['randomized_this_episode'] = True
    record['visual_context'] = visual_context(executor)
    if getattr(executor, '_genie_integration', None) is not None:
        executor._genie_integration['last_episode'] = copy.deepcopy(record)
    return record


def visual_context(executor):
    """记录实际外观，避免换背景来源或关闭新采样时丢失上回合残留的变化。"""
    import numpy as np
    import omni.usd
    from pxr import UsdGeom
    from scripts import genie_runtime
    stage = omni.usd.get_context().get_stage()
    cache = UsdGeom.XformCache()
    backgrounds = []
    state = getattr(executor, '_genie_integration', None) or {}
    if state.get('active') and state.get('stage') == stage.GetRootLayer().identifier:
        for prop in state.get('props', []):
            prim = stage.GetPrimAtPath(prop['path'])
            if prim:
                backgrounds.append({'source': 'genie', 'path': prop['path'],
                    'world_matrix': np.array(cache.GetLocalToWorldTransform(prim)).tolist()})
    for key, item in sorted(getattr(executor, '_simscene_attached', {}).items()):
        prim = stage.GetPrimAtPath(item['namespace'])
        if prim:
            backgrounds.append({'source': 'simscene', 'scene_id': key, 'path': item['namespace'],
                'source_sha256': item['source_sha256'],
                'world_matrix': np.array(cache.GetLocalToWorldTransform(prim)).tolist()})
    return {'stage_id': stage.GetRootLayer().identifier, 'backgrounds': backgrounds,
            'lights': genie_runtime._lights(stage), 'physics_randomized': False}


def current_metadata(executor, camera_path=None):
    from scripts.genie_runtime import episode_metadata
    view = getattr(executor, '_collection_view_randomization', None)
    if view and view.get('last_record'):
        record = copy.deepcopy(view['last_record'])
        if camera_path:
            import omni.usd
            from scripts.view_randomization import camera_info, same_camera
            actual = camera_info(omni.usd.get_context().get_stage(), camera_path)
            record['preview_camera'] = copy.deepcopy(record['camera'])
            record['camera_changed_since_preview'] = not same_camera(record['camera'], actual)
            record['camera'] = actual
        record.update(randomized_this_episode=False, preview_only=False, reused_preview=True,
                      visual_context=visual_context(executor))
        return record
    record = episode_metadata(executor) or {'schema_version': 'collection_visual_context_v1'}
    record.update(randomized_this_episode=False, visual_context=visual_context(executor))
    return record


def _prepare_simscene(executor, options):
    import hashlib
    import itertools
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
    from scripts import genie_runtime
    from scripts.simscene_live import _checkpoint, _verify

    stage = genie_runtime._idle(executor)
    before = _checkpoint(executor)
    owned = getattr(executor, '_simscene_attached', {})
    previous = getattr(executor, '_collection_simscene_randomization', None)
    if previous and previous['stage'] != stage.GetRootLayer().identifier:
        previous = None
    baselines = copy.deepcopy(previous['baselines']) if previous else {}
    cache = UsdGeom.BBoxCache(0, ['default', 'render', 'proxy'])
    transforms = UsdGeom.XformCache()
    profile = json.loads((Path(__file__).resolve().parents[1] / 'assets/genie/integration.json').read_text())['layout_profile']
    protected, _ = genie_runtime._protected(executor)
    genie_state = getattr(executor, '_genie_integration', None)
    if genie_state and genie_state.get('active') and genie_state.get('namespace'):
        prim = stage.GetPrimAtPath(genie_state['namespace'])
        if prim:
            bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if not bounds.IsEmpty():
                protected.append(('Genie背景', np.array(bounds.GetMin()), np.array(bounds.GetMax())))
    rng = np.random.default_rng(options['seed'])
    rows, placed = [], []
    targets = []
    for scene_id, item in sorted(owned.items()):
        selected = item.get('randomization_targets') or [{'object_id': None, 'namespace': item['namespace']}]
        for target in selected:
            key = scene_id + ('/' + target['object_id'] if target['object_id'] else '')
            targets.append((key, {**item, 'namespace': target['namespace'],
                                  'scene_id': scene_id, 'object_id': target['object_id']}))
    for key, item in targets:
        path = item['namespace']
        prim = stage.GetPrimAtPath(path)
        source = Path(item['source'])
        if (not prim or not source.is_file() or
                hashlib.sha256(source.read_bytes()).hexdigest() != item['source_sha256']):
            raise RuntimeError('SimScene 背景身份或源文件已改变，请重新附着：' + key)
        for child in Usd.PrimRange(prim):
            if (any(x.startswith(('Physics', 'Physx', 'Newton')) for x in child.GetAppliedSchemas())
                    or child.IsA(UsdPhysics.Joint) or child.IsA(UsdGeom.Camera)
                    or child.HasAPI(UsdLux.LightAPI)):
                raise RuntimeError('只允许无物理、相机和光源的 SimScene 静态背景')
        parent = transforms.GetLocalToWorldTransform(prim.GetParent())
        if key not in baselines:
            bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if bounds.IsEmpty():
                raise RuntimeError('SimScene 背景没有可测量几何：' + key)
            baselines[key] = {'source_sha256': item['source_sha256'], 'namespace': path,
                'world_matrix': np.array(transforms.GetLocalToWorldTransform(prim)).tolist(),
                'parent_matrix': np.array(parent).tolist(),
                'min': list(bounds.GetMin()), 'max': list(bounds.GetMax())}
        base = baselines[key]
        if (base['namespace'] != path or base['source_sha256'] != item['source_sha256'] or
                not np.allclose(base['parent_matrix'], np.array(parent), atol=1e-10, rtol=0)):
            raise RuntimeError('SimScene 背景父级或身份变化，请重新准备背景')
        delta = rng.uniform(-np.array(profile['position_jitter_m']), profile['position_jitter_m'])
        yaw = float(rng.uniform(-profile['yaw_jitter_rad'], profile['yaw_jitter_rad']))
        center = (np.array(base['min']) + base['max']) / 2
        shift = Gf.Matrix4d().SetTranslate(Gf.Vec3d(*(-center)))
        rotation = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), float(np.degrees(yaw))))
        shift_back = Gf.Matrix4d().SetTranslate(Gf.Vec3d(*(center + delta)))
        change = shift * rotation * shift_back
        corners = np.array(list(itertools.product(*zip(base['min'], base['max']))))
        moved = np.c_[corners, np.ones(len(corners))] @ np.array(change)
        lo, hi = moved[:, :3].min(0), moved[:, :3].max(0)
        overlap = genie_runtime._overlap(lo, hi, protected)
        if overlap or genie_runtime._overlap(lo, hi, placed, margin=.02):
            raise RuntimeError('随机背景侵入机器人/机构/巡检区或其它背景：' + str(overlap or key))
        placed.append((key, lo, hi))
        world = Gf.Matrix4d(*np.array(base['world_matrix']).reshape(-1).tolist()) * change
        local = world * parent.GetInverse()
        rows.append({'scene_id': item['scene_id'], 'object_id': item['object_id'],
                     'path': path, 'source': str(source),
                     'source_sha256': item['source_sha256'], 'delta_world_m': delta.tolist(),
                     'yaw_world_rad': yaw, 'world_matrix': np.array(world).tolist(),
                     'local_matrix': np.array(local).tolist()})
    if not rows:
        raise RuntimeError('没有已附着的 SimScene 静态背景')
    layer = previous['layer'] if previous else Sdf.Layer.CreateAnonymous('Collection_SimScene_Randomization.usda')
    original = layer.ExportToString()
    old_layers = list(stage.GetSessionLayer().subLayerPaths)
    old_genie = getattr(executor, '_genie_integration', None)
    old_genie_text = old_genie['layer'].ExportToString() if old_genie else None
    old_episode = copy.deepcopy(old_genie.get('last_episode')) if old_genie else None
    try:
        genie_runtime._strongest_owned_layer(stage, layer)
        with Usd.EditContext(stage, layer):
            for row in rows:
                xf = UsdGeom.Xformable(stage.GetPrimAtPath(row['path']))
                attr = stage.GetPrimAtPath(row['path']).GetAttribute('xformOp:transform:collectionRandomization')
                op = UsdGeom.XformOp(attr) if attr else xf.AddTransformOp(opSuffix='collectionRandomization')
                op.Set(Gf.Matrix4d(*np.array(row['local_matrix']).reshape(-1).tolist()))
                xf.SetXformOpOrder([op], resetXformStack=False)
        transforms.Clear()
        for row in rows:
            actual = np.array(transforms.GetLocalToWorldTransform(stage.GetPrimAtPath(row['path'])))
            if not np.allclose(actual, row['world_matrix'], atol=1e-8, rtol=0):
                raise RuntimeError('SimScene 背景变换读回与随机值不符')
        _verify(executor, before)
        if options['lights']:
            record = genie_runtime.prepare_episode(executor, options['seed'],
                        randomize_lights=True, randomize_layout=False)
        else:
            record = {'schema_version': 'genie_episode_randomization_v1', 'seed': options['seed'],
                      'lights': [], 'actual_lights': genie_runtime._lights(stage),
                      'physics_randomized': False, 'randomize_lights': False,
                      'capture_time_verified': False, 'parameter_readback_verified': True}
        record.update(background_source='simscene', objects=rows, layout_profile=profile,
                      actual_objects=rows, randomize_layout=True,
                      object_frame='世界系增量；每个 SimScene 物体或旧覆盖层绕自身包络中心旋转',
                      matrix_convention='USD/Gf 行向量：p_world = p_local @ world_matrix；最后一行为平移',
                      requested_options=copy.deepcopy(options))
        executor._collection_simscene_randomization = {'stage': stage.GetRootLayer().identifier,
            'layer': layer, 'baselines': baselines, 'last_episode': copy.deepcopy(record)}
        if getattr(executor, '_genie_integration', None) is not None:
            executor._genie_integration['last_episode'] = copy.deepcopy(record)
        return record
    except Exception:
        layer.ImportFromString(original)
        stage.GetSessionLayer().subLayerPaths = old_layers
        if old_genie:
            old_genie['layer'].ImportFromString(old_genie_text)
            old_genie['last_episode'] = old_episode
        executor._genie_integration = old_genie
        executor.world.pause()
        _verify(executor, before)
        raise
