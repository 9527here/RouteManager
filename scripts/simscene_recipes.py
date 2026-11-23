"""SimScene 控制环境中的 Genie 场景配方；只编译 USD 和编辑持久方案。"""
import hashlib
import json
import re
import time
import uuid
from pathlib import Path


def _json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def origin_path(store, scene_id):
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_-]{0,63}', scene_id):
        raise ValueError('SimScene 方案名应以字母开头，仅使用字母、数字、下划线和短横线')
    return store.path / 'route_provenance' / (scene_id + '.json')


def origin_for_scene(store, scene):
    """只为当前仍匹配的资产保留 Genie 来源，避免替换模型后沿用旧标签。"""
    path = origin_path(store, scene['scene_id'])
    if not path.is_file():
        return {'provider': 'simscene', 'objects': {}}
    result = json.loads(path.read_text())
    matched = {}
    for name, origin in result.get('objects', {}).items():
        asset = scene['objects'].get(name, {}).get('asset_path')
        if asset and Path(asset).resolve() == Path(origin['asset_path']).resolve() and Path(asset).is_file():
            if hashlib.sha256(Path(asset).read_bytes()).hexdigest() == origin['asset_sha256']:
                matched[name] = origin
    return {**result, 'objects': matched, 'current_revision': scene['revision']}


def _components(plan, directory):
    """拆为可独立编辑的静态物体；原生成场景和资产保持只读。"""
    from pxr import Usd, UsdGeom, Gf
    source = Path(plan['scene_path']).resolve()
    if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest() != plan['scene_sha256']:
        raise ValueError('Genie 场景文件缺失或 hash 已变化')
    scene = Usd.Stage.Open(str(source))
    if UsdGeom.GetStageMetersPerUnit(scene) != 1. or UsdGeom.GetStageUpAxis(scene) != 'Z':
        raise ValueError('Genie 场景必须为 Z-up 米制')
    result = []
    for i, row in enumerate(plan['objects']):
        source_prim = '/World/Objects/prop_' + str(i)
        if not scene.GetPrimAtPath(source_prim):
            raise ValueError('Genie 场景缺少已登记物体')
        destination = directory / ('prop_' + str(i) + '.usda')
        stage = Usd.Stage.CreateNew(str(destination))
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        UsdGeom.SetStageUpAxis(stage, 'Z')
        root = UsdGeom.Xform.Define(stage, '/World')
        stage.SetDefaultPrim(root.GetPrim())
        child = UsdGeom.Xform.Define(stage, '/World/Asset').GetPrim()
        child.GetReferences().AddReference(str(source), source_prim)
        # 外层位姿交给 SimScene 方案；保留原网格及其落地高度修正。
        child.GetAttribute('xformOp:translate').Set(Gf.Vec3d(0.))
        child.GetAttribute('xformOp:orient').Set(Gf.Quatf(1.))
        stage.GetRootLayer().Save()
        result.append({'id': 'prop_' + str(i), 'asset_id': row['asset_id'],
                       'asset_path': str(destination),
                       'asset_sha256': hashlib.sha256(destination.read_bytes()).hexdigest(),
                       'position_m': row['position_m'], 'orientation_wxyz': row['orientation_wxyz']})
    return result


def from_genie(plan_path, scene_id=''):
    from simscene.scene import SceneStore
    from simscene_mcp import live, preview
    plan_path = Path(plan_path).expanduser().resolve()
    plan = json.loads(plan_path.read_text())
    if plan.get('schema_version') != 'genie_scene_plan_v1' or plan.get('physics_enabled') is not False:
        raise ValueError('请选择 Genie 生成的静态背景方案')
    if not isinstance(plan.get('objects'), list) or not 1 <= len(plan['objects']) <= 6:
        raise ValueError('Genie 背景应含 1～6 个物体')
    # 仿真主线程只读检查当前位置、视锥与保留区；此步骤不应用/重置场景。
    placement = live('preview_genie', plan_path=str(plan_path))
    scene_id = scene_id.strip() or ('genie_' + time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:6])
    store = SceneStore()
    origin_path(store, scene_id)  # 在创建目录前验证 ID
    scene = store.open(scene_id)
    if scene['revision'] != 0 or scene['objects']:
        raise ValueError('方案名称已存在，请填写新名称；已有方案可用 SimScene 的版本化编辑接口修改')
    directory = store.path / 'route_assets' / scene_id / uuid.uuid4().hex[:12]
    directory.mkdir(parents=True, exist_ok=False)
    components = _components(plan, directory)
    anchor = placement['anchor_m']
    operations = []
    for item in components:
        operations.append({'op': 'add', 'id': item['id'], 'object': {
            'kind': 'asset', 'asset_path': item['asset_path'], 'asset_physics': 'visual_only',
            'asset_lights': 'disabled', 'position': [a+b for a, b in zip(anchor, item['position_m'])],
            'orientation_wxyz': item['orientation_wxyz'], 'class_label': item['asset_id']}})
    edited = store.apply(scene_id, 0, 'genie_' + uuid.uuid4().hex[:12], operations)
    origin = {'provider': 'genie_sim', 'origin_revision': edited['revision'],
              'genie_plan_path': str(plan_path), 'genie_scene_sha256': plan['scene_sha256'],
              'asset_index_hash': plan.get('asset_index_hash'), 'seed': plan['seed'],
              'source_files': plan.get('source_files'), 'docker': plan.get('docker'),
              'generation_method': plan.get('generation_method'), 'llm': plan.get('llm'),
              'objects': {item['id']: item for item in components}}
    _json(origin_path(store, scene_id), origin)
    exported = preview(scene_id)
    return {**exported, 'placement': placement, 'expected_stage': placement['expected_stage'],
            'expected_session': placement['expected_session'], 'applied_to_live_scene': False}
