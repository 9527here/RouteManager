"""基于实际采集相机的背景/光照随机化；不生成地面杂物，不推进物理。"""
import copy
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'outputs/view_randomization'
CODE_SHA256 = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
PROFILE = {
    'palette_srgb': [[.35, .38, .41], [.52, .48, .40], [.30, .42, .48], [.56, .56, .54]],
    'color_jitter': [-.06, .06], 'roughness': [.35, .9], 'pattern_scale_m': [.4, 1.2],
    'ambient_exposure_ev': [-.7, .7], 'temperature_kelvin': [4000., 8000.],
    'key_intensity': [350., 1100.], 'key_angle_deg': [5., 25.],
    'key_azimuth_deg': [-180., 180.], 'key_elevation_deg': [20., 75.],
    'ceiling_height_m':5.5,'ceiling_intensity':[10000.,12000.],
    'ceiling_temperature_kelvin':[5000.,6200.],
    'source': '视觉增强工程范围，非实物标定',
}


def ray_box_distances(origins, directions, lower, upper):
    """允许地面这样的零厚度包络，平行于表面且不相交的射线直接排除。"""
    origins, directions = np.broadcast_arrays(np.asarray(origins), np.asarray(directions))
    lower, upper = np.asarray(lower), np.asarray(upper)
    parallel = np.abs(directions) < 1e-12
    outside = np.any(parallel & ((origins < lower) | (origins > upper)), axis=-1)
    inverse = np.divide(1., directions, out=np.zeros_like(directions), where=~parallel)
    a, b = (lower-origins)*inverse, (upper-origins)*inverse
    near = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=-1)
    far = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=-1)
    return np.where(~outside & (far >= np.maximum(near, 0.)), np.maximum(near, 0.), np.inf)


def camera_rays(camera):
    grid = np.linspace(-.9, .9, 11)
    x, y = np.meshgrid(grid, grid)
    xy = np.c_[x.ravel(), y.ravel()]
    inverse = np.linalg.inv(np.asarray(camera['projection_matrix']))
    def unproject(z):
        points = np.c_[xy, np.full(len(xy), z), np.ones(len(xy))] @ inverse
        points /= points[:, 3:4]
        points = points @ np.asarray(camera['world_matrix'])
        return points[:, :3]/points[:, 3:4]
    near, far = unproject(-1.), unproject(1.)
    origins = near if camera['projection'] == 'orthographic' else np.tile(camera['world_matrix'][3][:3], (len(xy), 1))
    directions = far-origins
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    return origins, directions


def visible_samples(camera, lower, upper, blockers=()):
    origins, directions = camera_rays(camera)
    distance = ray_box_distances(origins, directions, lower, upper)
    nearest = np.full(len(distance), np.inf)
    for lo, hi in blockers:
        nearest = np.minimum(nearest, ray_box_distances(origins, directions, lo, hi))
    points = origins + directions*np.where(np.isfinite(distance), distance, 0.)[:, None]
    local = np.c_[points, np.ones(len(points))] @ np.linalg.inv(np.asarray(camera['world_matrix']))
    depth = -local[:, 2]
    valid = (np.isfinite(distance) & (depth >= camera['clipping'][0])
             & (depth <= camera['clipping'][1]) & (distance <= nearest+1e-5))
    return int(valid.sum())


def camera_info(stage, path):
    from pxr import UsdGeom
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsA(UsdGeom.Camera):
        raise ValueError('请选择场景已有的采集相机：' + path)
    if any('OmniLensDistortion' in schema for schema in prim.GetAppliedSchemas()):
        raise ValueError('当前视野筛选尚未支持畸变相机，请选择已有透视/正交相机')
    camera = UsdGeom.Camera(prim).GetCamera()
    world = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    camera.transform = world
    projection = camera.frustum.ComputeProjectionMatrix()
    return {'path': path, 'projection': str(UsdGeom.Camera(prim).GetProjectionAttr().Get()),
            'world_matrix': np.array(world).tolist(), 'projection_matrix': np.array(projection).tolist(),
            'clipping': [float(camera.clippingRange.GetMin()), float(camera.clippingRange.GetMax())],
            'focal_length': float(camera.focalLength),
            'horizontal_aperture': float(camera.horizontalAperture),
            'vertical_aperture': float(camera.verticalAperture),
            'matrix_convention': 'USD/Gf 行向量，光轴为相机局部 -Z'}


def same_camera(first, second):
    return (first.get('path') == second.get('path') and first.get('projection') == second.get('projection')
            and all(np.allclose(first[key], second[key], atol=1e-7, rtol=1e-8)
                    for key in ('world_matrix', 'projection_matrix', 'clipping')))


def _rng(seed, name):
    key = int(hashlib.sha256(name.encode()).hexdigest()[:8], 16)
    return np.random.default_rng(np.random.SeedSequence([seed, key]))


def sample_material(seed, path):
    rng = _rng(seed, path)
    palette = np.array(PROFILE['palette_srgb'])
    color = np.clip(palette[int(rng.integers(len(palette)))] + rng.uniform(*PROFILE['color_jitter'], size=3), .18, .8)
    return {'path': path, 'color': color.tolist(),
            'roughness': float(rng.uniform(*PROFILE['roughness'])), 'style': str(rng.choice(['tiles', 'bands', 'grain'])),
            'pattern_scale_m': float(rng.uniform(*PROFILE['pattern_scale_m']))}


def sample_key_light(seed):
    rng = _rng(seed, 'world_key_light')
    azimuth = float(rng.uniform(*PROFILE['key_azimuth_deg']))
    elevation = float(rng.uniform(*PROFILE['key_elevation_deg']))
    a, e = np.radians([azimuth, elevation])
    return {'azimuth_deg': azimuth, 'elevation_deg': elevation,
            'direction_world': [float(np.cos(e)*np.cos(a)), float(np.cos(e)*np.sin(a)), -float(np.sin(e))],
            'intensity': float(rng.uniform(*PROFILE['key_intensity'])),
            'temperature': float(rng.uniform(*PROFILE['temperature_kelvin'])),
            'angle_deg': float(rng.uniform(*PROFILE['key_angle_deg']))}


def sample_ceiling_lights(seed):
    rng=_rng(seed,'factory_ceiling_rig')
    temperature=float(rng.uniform(*PROFILE['ceiling_temperature_kelvin']))
    intensity=float(rng.uniform(*PROFILE['ceiling_intensity']))
    return [{'position_m':[float(x+rng.uniform(-.1,.1)),float(y+rng.uniform(-.1,.1)),PROFILE['ceiling_height_m']],
             'direction_world':[0.,0.,-1.],'width_m':1.8,'height_m':.45,
             'intensity':float(intensity*rng.uniform(.94,1.06)),
             'temperature':float(np.clip(temperature+rng.uniform(-100.,100.),5000.,6200.))}
            for y in (-2.5,1.5,5.5) for x in (-3.,0.,3.)]


def sample_floor_material(seed,path,style='random'):
    rng=_rng(seed,path+'/floor');styles=('concrete','epoxy','tiles','marked')
    if style=='random':style=str(rng.choice(styles))
    if style not in styles:raise ValueError('不支持的地面样式')
    color=np.array({'concrete':[.54,.55,.53],'epoxy':[.36,.44,.41],
                    'tiles':[.53,.55,.55],'marked':[.48,.50,.48]}[style])+rng.uniform(-.035,.035,3)
    item={'path':path,'style':'floor_'+style,'floor_style':style,
          'color':color.tolist(),'roughness':float(rng.uniform(.68,.92)),
          'pattern_scale_m':{'concrete':2.,'epoxy':4.,'tiles':1.2,'marked':3.}[style],
          'source':'程序地坪涂层；几何/物理保持原样'}
    manifest=ROOT/'outputs/view_randomization/nvidia_factories/assets/manifest.json'
    if style in ('concrete','marked') and manifest.is_file():
        part=json.loads(manifest.read_text()).get('parts',{}).get('SM_floor02.usd',{})
        textures=part.get('base_color_textures',[])
        if textures:
            item.update(base_texture=textures[0]['texture'],base_texture_sha256=textures[0]['sha256'],
                        source_url=part['source_url'],source='NVIDIA混凝土纹理增强')
    return item


def render_occluder(visibility, schemas):
    return visibility != 'invisible' and not any('Trigger' in schema for schema in schemas)


def _texture(seed, material):
    from PIL import Image
    rng = _rng(seed, material['path'] + '/texture')
    y, x = np.mgrid[:256, :256]
    if material['style'].startswith('floor_'):
        value=rng.uniform(.94,1.03,(256,256))
        if material.get('base_texture'):
            with Image.open(material['base_texture']) as source:base=np.asarray(source.convert('RGB').resize((256,256)),dtype=float).mean(-1)
            value*=np.clip(base/max(float(base.mean()),1.),.65,1.25)
        if material['floor_style']=='tiles':value*=np.where((x<5)|(y<5),.48,1.)
    elif material['style'] == 'tiles':
        value = np.where((x < 6) | (y < 6), .55, 1.)
    elif material['style'] == 'bands':
        value = np.where(((x+y)//32) % 2, .68, 1.)
    else:
        value = rng.uniform(.8, 1., (256, 256))
    rgb = np.clip(value[:, :, None]*np.asarray(material['color'])*255, 0, 255).astype(np.uint8)
    if material.get('floor_style')=='marked':rgb[(y<8)|(y>247)]=[215,177,38]
    digest = hashlib.sha256(rgb.tobytes()).hexdigest()
    path = OUTPUT / 'textures' / (digest + '.png')
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        Image.fromarray(rgb).save(path)
    return path, hashlib.sha256(path.read_bytes()).hexdigest()


def _candidates(executor, stage, camera):
    from pxr import UsdGeom
    from scripts.genie_runtime import _protected, _environment_light
    protected, _ = _protected(executor)
    blockers = []
    for name, lo, hi in protected:
        if not name.startswith('/') or 'NavMesh' in name:
            continue
        prim = stage.GetPrimAtPath(name)
        imageable = UsdGeom.Imageable(prim) if prim else None
        # 导航触发器/隐藏碰撞体只参与保护，不是会遮住相机的可见物体。
        if not imageable or not render_occluder(str(imageable.ComputeVisibility()), prim.GetAppliedSchemas()):
            continue
        blockers.append((lo, hi))
    cache = UsdGeom.BBoxCache(0, ['default', 'render', 'proxy'])
    static_backgrounds = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if (prim.IsA(UsdGeom.Mesh) and _environment_light(path)
                and not path.startswith('/World/CollectionViewRandomization')
                and any(word in path.lower() for word in ('ground', 'floor', 'wall', 'background', 'backdrop', '/simscene/', '地面', '墙', '背景'))
                and UsdGeom.Imageable(prim).ComputeVisibility() != UsdGeom.Tokens.invisible):
            box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if not box.IsEmpty():
                static_backgrounds.append((path, np.array(box.GetMin()), np.array(box.GetMax())))
    rows, skipped = [], []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        lower_name = path.lower()
        # 只改变背景表面。操作目标、机器人和信号灯不因颜色相似被选中。
        if (not prim.IsA(UsdGeom.Mesh) or not _environment_light(path)
                or path.startswith('/World/CollectionViewRandomization')
                or not any(word in lower_name for word in ('ground', 'floor', 'wall', 'background', 'backdrop', '/simscene/', '地面', '墙', '背景'))):
            continue
        imageable = UsdGeom.Imageable(prim)
        if imageable.ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            continue
        other_backgrounds = [(lo, hi) for other, lo, hi in static_backgrounds if other != path]
        count = visible_samples(camera, np.array(box.GetMin()), np.array(box.GetMax()), blockers + other_backgrounds)
        if count < 2:
            skipped.append({'path': path, 'reason': '相机视锥/前景遮挡采样不可见', 'visible_samples': count})
            continue
        rows.append({'path': path, 'visible_samples': count})
    return rows, skipped


def _state(executor, stage):
    from pxr import Sdf
    state = getattr(executor, '_collection_view_randomization', None)
    if state and (state['stage'] != stage.GetRootLayer().identifier
                  or state.get('session') != stage.GetSessionLayer().identifier):
        state = None
    if state is None:
        state = {'stage': stage.GetRootLayer().identifier,
                 'session': stage.GetSessionLayer().identifier,
                 'layer': Sdf.Layer.CreateAnonymous('Collection_ViewRandomization.usda'),
                 'light_baselines': None, 'material_records': {}, 'last_record': None}
        executor._collection_view_randomization = state
    return state


def _viewport_light_snapshot(stage):
    import carb
    from pxr import Sdf
    prop='/OmniKit_Viewport_LightRig.visibility';session=stage.GetSessionLayer()
    backup=Sdf.Layer.CreateAnonymous('ViewportLightingVisibility.usda')
    had=bool(session.GetObjectAtPath(prop))
    if had:
        Sdf.CreatePrimInLayer(backup,'/OmniKit_Viewport_LightRig')
        Sdf.CopySpec(session,prop,backup,prop)
    return {'backup':backup,'had_visibility':had,
            'view_lighting':carb.settings.get_settings().get('/rtx/useViewLightingMode')}


def _restore_viewport_lights(stage,snapshot):
    import carb
    from pxr import Sdf,Usd
    rig=stage.GetPrimAtPath('/OmniKit_Viewport_LightRig')
    if rig:
        with Usd.EditContext(stage,stage.GetSessionLayer()):rig.RemoveProperty('visibility')
        if snapshot['had_visibility']:
            Sdf.CopySpec(snapshot['backup'],'/OmniKit_Viewport_LightRig.visibility',stage.GetSessionLayer(),'/OmniKit_Viewport_LightRig.visibility')
    settings=carb.settings.get_settings();value=snapshot['view_lighting']
    if value is not None:settings.set_bool('/rtx/useViewLightingMode',bool(value))


def _use_factory_viewport_lights(stage):
    import carb
    from pxr import Usd,UsdGeom
    rig=stage.GetPrimAtPath('/OmniKit_Viewport_LightRig')
    if rig:
        # 只屏蔽Kit预览灯，不切换会重写全部场景灯可见性的菜单动作。
        with Usd.EditContext(stage,stage.GetSessionLayer()):UsdGeom.Imageable(rig).CreateVisibilityAttr().Set('invisible')
        if UsdGeom.Imageable(rig).ComputeVisibility()!='invisible':raise RuntimeError('视口预览灯未关闭，未应用工厂照明')
    carb.settings.get_settings().set_bool('/rtx/useViewLightingMode',False)


def apply(executor, options, preview=False):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade
    from scripts.genie_runtime import _idle, _lights, _strongest_owned_layer
    from scripts.simscene_live import _checkpoint, _verify
    stage = _idle(executor)
    seed = options['seed']
    camera = camera_info(stage, options.get('camera_path') or '/OmniverseKit_Persp')
    before = _checkpoint(executor)
    factory = None
    if options.get('factory_enabled') and options.get('background'):
        from scripts.factory_backgrounds import prepare_for_view, prepared_for_view
        factory = (prepared_for_view(executor, options, camera) if options.get('factory_prepared') else
                   prepare_for_view(executor, seed, options.get('factory_id', 'random'), camera))
        _verify(executor, before)
    candidates, skipped = (_candidates(executor, stage, camera)
        if options.get('surface_materials') or options.get('background') and not options.get('factory_enabled') else ([], []))
    state = _state(executor, stage)
    layer = state['layer']
    old_layers = list(stage.GetSessionLayer().subLayerPaths)
    previous = layer.ExportToString()
    previous_materials = copy.deepcopy(state['material_records'])
    viewport_previous=_viewport_light_snapshot(stage)
    if not state.get('viewport_baseline'):state['viewport_baseline']=viewport_previous
    pool = dict(state.get('factory_pool', {}))
    previous_factory = (state.get('last_record') or {}).get('factory_background')
    if previous_factory:
        pool[previous_factory['namespace']] = previous_factory['scene_path']
    materials, lights = [], []
    if state['light_baselines'] is None:
        state['light_baselines'] = [copy.deepcopy(row) for row in _lights(stage) if not row['path'].startswith('/World/CollectionViewRandomization')]
    physics_materials = {row['path']: str(UsdShade.MaterialBindingAPI(stage.GetPrimAtPath(row['path'])).ComputeBoundMaterial(materialPurpose='physics')[0].GetPath())
                         for row in candidates}
    try:
        # 每次预览完整替换本层，避免旧工厂、旧灯和地面着色累积。
        from scripts.factory_backgrounds import clear_visual_layer
        clear_visual_layer(layer, pool)
        state['material_records'] = {}
        _strongest_owned_layer(stage, layer)
        if options.get('lights'):_use_factory_viewport_lights(stage)
        else:_restore_viewport_lights(stage,state['viewport_baseline'])
        with Usd.EditContext(stage, layer):
            if factory:
                from scripts.factory_backgrounds import attach
                factory = attach(stage, factory)
            for row in candidates:
                item = (sample_floor_material(seed,row['path'],options.get('floor_style','random'))
                        if any(word in row['path'].lower() for word in ('ground','floor','地面')) else sample_material(seed,row['path']))
                item['visible_samples'] = row['visible_samples']
                texture, digest = _texture(seed, item)
                name = hashlib.sha256(row['path'].encode()).hexdigest()[:16]
                material = UsdShade.Material.Define(stage, '/World/CollectionViewRandomization/Materials/m_' + name)
                shader = UsdShade.Shader.Define(stage, str(material.GetPath()) + '/Surface')
                shader.CreateIdAttr('UsdPreviewSurface')
                shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(item['roughness'])
                shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.)
                shader.CreateOutput('surface', Sdf.ValueTypeNames.Token)
                tex = UsdShade.Shader.Define(stage, str(material.GetPath()) + '/Texture')
                tex.CreateIdAttr('UsdUVTexture')
                tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(texture))
                tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
                for axis in ('S', 'T'):
                    tex.CreateInput('wrap'+axis, Sdf.ValueTypeNames.Token).Set('repeat')
                tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
                uv = UsdShade.Shader.Define(stage, str(material.GetPath()) + '/UV')
                uv.CreateIdAttr('UsdPrimvarReader_float2')
                uv.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
                uv.CreateOutput('result', Sdf.ValueTypeNames.Float2)
                tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), 'result')
                shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
                material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
                prim = stage.GetPrimAtPath(row['path'])
                mesh = UsdGeom.Mesh(prim)
                points = np.asarray(mesh.GetPointsAttr().Get())
                axes = np.argsort(np.ptp(points, axis=0))[-2:]
                st = (points[:, axes]/item['pattern_scale_m']).tolist()
                UsdGeom.PrimvarsAPI(prim).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(st)
                binding = UsdShade.MaterialBindingAPI.Apply(prim)
                # 显式视觉用途，不改 allPurpose/physics 关系，保留原摩擦材质解析。
                for purpose in ('full', 'preview'):
                    binding.Bind(material, bindingStrength=UsdShade.Tokens.strongerThanDescendants, materialPurpose=purpose)
                    if binding.ComputeBoundMaterial(materialPurpose=purpose)[0].GetPath() != material.GetPath():
                        raise RuntimeError('背景视觉绑定被更强意见覆盖，未应用预览')
                actual_physics = binding.ComputeBoundMaterial(materialPurpose='physics')[0]
                if str(actual_physics.GetPath()) != physics_materials[row['path']]:
                    raise RuntimeError('背景视觉材质意外影响物理材质，已拒绝')
                item.update(texture=str(texture), texture_sha256=digest, material=str(material.GetPath()))
                item['roughness'] = float(shader.GetInput('roughness').Get())
                materials.append(item)
                state['material_records'][item['path']] = copy.deepcopy(item)
            if options.get('lights'):
                for baseline in state['light_baselines']:
                    prim = stage.GetPrimAtPath(baseline['path'])
                    if not prim:
                        raise RuntimeError('环境光源已改变，请重新准备场景')
                    rng = _rng(seed, baseline['path'])
                    intensity = (0. if prim.IsA(UsdLux.DistantLight) else float(baseline['intensity']*.4*2**rng.uniform(-.15,.15)))
                    temperature = float(rng.uniform(*PROFILE['ceiling_temperature_kelvin']))
                    light = UsdLux.LightAPI(prim)
                    light.GetIntensityAttr().Set(intensity)
                    light.GetEnableColorTemperatureAttr().Set(True)
                    light.GetColorTemperatureAttr().Set(temperature)
                    actual = [float(light.GetIntensityAttr().Get()), float(light.GetColorTemperatureAttr().Get())]
                    if not np.allclose(actual, [intensity, temperature], rtol=1e-5, atol=1e-4):
                        raise RuntimeError('环境光照写入后读回不符，已拒绝预览')
                    lights.append({'path': baseline['path'], 'intensity': actual[0], 'temperature': actual[1]})
                # 工厂顶置矩形灯组向下照射，以位置和小幅亮度/色温变化形成室内光影。
                for index,params in enumerate(sample_ceiling_lights(seed)):
                    light=UsdLux.RectLight.Define(stage,'/World/CollectionViewRandomization/CeilingLights/Lamp_'+str(index))
                    light.GetIntensityAttr().Set(params['intensity'])
                    light.GetEnableColorTemperatureAttr().Set(True)
                    light.GetColorTemperatureAttr().Set(params['temperature'])
                    light.CreateWidthAttr().Set(params['width_m']);light.CreateHeightAttr().Set(params['height_m'])
                    light.CreateNormalizeAttr().Set(False)
                    UsdGeom.Xformable(light).AddTranslateOp().Set(Gf.Vec3d(*params['position_m']))
                    actual=UsdGeom.XformCache().GetLocalToWorldTransform(light.GetPrim())
                    direction=np.array(actual.TransformDir(Gf.Vec3d(0,0,-1)))
                    if not np.allclose(direction,[0,0,-1],atol=1e-8):raise RuntimeError('顶部灯方向读回不符')
                    lights.append({**params,'path':str(light.GetPath()),'type':'RectLight',
                        'intensity':float(light.GetIntensityAttr().Get()),'temperature':float(light.GetColorTemperatureAttr().Get()),
                        'direction_world':direction.tolist(),'world_matrix':np.array(actual).tolist()})
        view = getattr(executor.articulation, '_physics_view', None)
        if view is None or not view.check():
            from scripts.valve_station import rebind_existing_views
            rebind_existing_views(executor)
        preserved = _verify(executor, before)
        owned_factories = {path: bool(stage.GetPrimAtPath(path) and stage.GetPrimAtPath(path).IsActive()) for path in pool}
        if factory:
            owned_factories[factory['namespace']] = bool(stage.GetPrimAtPath(factory['namespace']).IsActive())
        if sum(owned_factories.values()) != int(factory is not None):
            raise RuntimeError('工厂背景切换后活跃视觉根数量不符')
        actual_lights = []
        for light in _lights(stage):
            prim = stage.GetPrimAtPath(light['path'])
            light['world_matrix'] = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim)).tolist()
            actual_lights.append(light)
        record = {'schema_version': 'camera_visual_randomization_v1', 'seed': seed,
                  'camera': camera, 'lighting_model':'factory_ceiling_rect_v1', 'viewport_rig_disabled':bool(options.get('lights')), 'background_materials': materials, 'lights': lights, 'skipped': skipped,
                  'actual_background_materials': copy.deepcopy(list(state['material_records'].values())),
                  'actual_lights': actual_lights,
                  'factory_background': factory,
                  'owned_factory_active': owned_factories,
                  'visible_only': True, 'objects_generated': len(factory.get('parts', [])) if factory else 0,
                  'task_objects_changed': False, 'physics_randomized': False,
                  'robot_state_preserved': preserved, 'preview_only': bool(preview),
                  'visibility_method': '实际相机射线网格与背景/前景包络的保守筛选；RGB效果另行验证',
                  'ranges_source': '视觉增强工程范围，不是实物光度/材质标定'}
        record.update(profile=copy.deepcopy(PROFILE), implementation_sha256=CODE_SHA256)
        OUTPUT.mkdir(parents=True, exist_ok=True)
        temporary = OUTPUT/'last_preview.tmp'
        temporary.write_text(json.dumps(record, ensure_ascii=False, indent=2))
        temporary.replace(OUTPUT/'last_preview.json')
        state['last_record'] = copy.deepcopy(record)
        if factory:
            pool[factory['namespace']] = factory['scene_path']
        state['factory_pool'] = pool
        executor._collection_view_last_record = copy.deepcopy(record)
        return record
    except Exception:
        _restore_viewport_lights(stage,viewport_previous)
        layer.ImportFromString(previous)
        state['material_records'] = previous_materials
        stage.GetSessionLayer().subLayerPaths = old_layers
        view = getattr(executor.articulation, '_physics_view', None)
        if view is None or not view.check():
            from scripts.valve_station import rebind_existing_views
            rebind_existing_views(executor)
        _verify(executor, before)
        raise


def restore(executor):
    from scripts.genie_runtime import _idle
    from scripts.simscene_live import _checkpoint, _verify
    stage = _idle(executor)
    state = getattr(executor, '_collection_view_randomization', None)
    if not state or state['stage'] != stage.GetRootLayer().identifier or state.get('session') != stage.GetSessionLayer().identifier:
        return {'restored': False, 'message': '当前场景没有预览变化'}
    before = _checkpoint(executor)
    if state.get('viewport_baseline'):_restore_viewport_lights(stage,state['viewport_baseline'])
    layers = list(stage.GetSessionLayer().subLayerPaths)
    pool = dict(state.get('factory_pool', {}))
    factory = (state.get('last_record') or {}).get('factory_background')
    if factory:
        pool[factory['namespace']] = factory['scene_path']
    if state['layer'].identifier in layers:
        if pool:
            from scripts.factory_backgrounds import clear_visual_layer
            clear_visual_layer(state['layer'], pool)
        else:
            layers.remove(state['layer'].identifier)
            stage.GetSessionLayer().subLayerPaths = layers
        from scripts.valve_station import rebind_existing_views
        rebind_existing_views(executor)
    state['last_record'] = None
    state['material_records'] = {}
    state['viewport_baseline']=None
    state['factory_pool'] = pool
    executor._collection_view_last_record = None
    return {'restored': True, 'state_preserved': _verify(executor, before)}
