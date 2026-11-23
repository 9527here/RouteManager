"""Docker 内的 Genie 资产/布局/DSL 编译器；不导入 Isaac、不启动仿真。"""
import contextlib
import hashlib
import importlib.util
import json
import os
import random
import sys
import traceback
from pathlib import Path
from types import SimpleNamespace

SOURCE = Path('/genie_source')
ASSETS = Path('/opt/geniesim_assets')


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def catalogue(query, limit=40):
    from geniesim_assets import ASSETS_INDEX
    aliases = {'瓶': 'bottle', '纸箱': 'carton', '盒': 'box', '杯': 'cup mug',
               '工具': 'tool', '扳手': 'wrench', '螺丝刀': 'screwdriver', '罐': 'can'}
    text = query.lower()
    words = text.split()
    words += [word for key, value in aliases.items() if key in text for word in value.split()]
    words = sorted(set(words))
    result = []
    for asset_id, item in ASSETS_INDEX.items():
        # 未标定的关节资产只用于后续专门迁移，不能当作本轮背景装饰加载。
        if item.get('has_joint') or item.get('has_articulation'):
            continue
        boxes = [x for x in item.get('shapes', []) if x.get('name') == 'bbox']
        if not boxes or max(boxes[0].get('size', [100])) > .6:
            continue
        if not (ASSETS / item['url']).is_file():
            continue
        description = json.dumps(item.get('description', {}), ensure_ascii=False).lower()
        score = sum((5 if word in asset_id.lower() else 1 if word in description else 0) for word in words if word)
        if not score:
            continue
        result.append({'asset_id': asset_id, 'size_m': boxes[0]['size'],
                       'description': item.get('description', {}), 'score': score})
    result.sort(key=lambda x: (-x['score'], not x['asset_id'].startswith('genie_'), x['asset_id']))
    # 多类别描述不能被数量更多的瓶子淹没，否则 LLM 根本看不到纸箱等候选。
    groups = [[x for x in result if word in x['asset_id'].lower()] for word in words]
    balanced, seen = [], set()
    for i in range(max((len(x) for x in groups), default=0)):
        for group in groups:
            if i < len(group) and group[i]['asset_id'] not in seen:
                balanced.append(group[i]);seen.add(group[i]['asset_id'])
    balanced.extend(x for x in result if x['asset_id'] not in seen)
    return balanced[:limit]


def sample_layout(asset_ids, seed, profile):
    """直接调用本机 Genie 的 SAMPLE 布局；显式适配其毫米内部矩阵。"""
    import numpy as np
    from client.layout.layout_generate import LayoutGenerator
    from geniesim_assets import ASSETS_INDEX
    random.seed(seed)
    np.random.seed(seed)
    spacing = float(profile['slot_spacing_m'])
    slots = [{'position': [spacing * (i % 3 - 1), spacing * (i // 3), 0.],
              'quaternion': [1., 0., 0., 0.],
              'random': {'delta_position': profile['position_jitter_m'],
                         'delta_angle': profile['yaw_jitter_rad']}} for i in range(6)]
    infos, objects = {}, {}
    for i, asset_id in enumerate(asset_ids):
        key = 'prop_' + str(i)
        if asset_id not in ASSETS_INDEX:
            raise ValueError('资产不在 Genie 索引中：' + asset_id)
        infos[key] = {'workspace_relative_orientation': [1., 0., 0., 0.], 'upAxis': ['z']}
        objects[key] = SimpleNamespace(obj_pose=None)
    generator = LayoutGenerator({'poses': slots}, infos, objects, list(infos), [])
    result = generator()
    if result is None or len(result) != len(asset_ids):
        raise ValueError('Genie 布局没有生成全部物体')
    return [{'asset_id': asset_id, 'position_m': info['position'],
             'orientation_wxyz': info['quaternion']} for asset_id, info in zip(asset_ids, result)]


def compile_scene(rows, seed, output):
    """用受控模板调用原 DSL，不执行模型返回的 Python。"""
    import numpy as np
    from pxr import Usd, UsdGeom, UsdUtils, Sdf
    import geniesim_generator.scene_language.mi_helper  # 实现 primitive_call 的 Hole
    import geniesim_generator.helper as helper
    import geniesim_generator.utils.usd as serializer
    from geniesim_assets import ASSETS_INDEX

    helper.SEED = seed
    random.seed(seed)
    np.random.seed(seed)
    template = '''from geniesim_generator.helper import *

@register()
def scene_prop(oid, position, orientation) -> Shape:
    shape = library_call("usd", oid=oid, keywords=["background", oid])
    center = get_object_info(shape)["center"]
    shape = transform_shape(shape, translation_matrix(-np.array(center)))
    xyzw = [*orientation[1:], orientation[0]]
    matrix = make_pose_matrix(quaternion_to_rotation_matrix(xyzw), position)
    return transform_shape(shape, matrix)

@register()
def root_scene() -> Shape:
    return concat_shapes(*[library_call("scene_prop", oid=row["asset_id"],
        position=row["position_m"], orientation=row["orientation_wxyz"])
        for row in ROUTEMANAGER_ROWS])
'''
    (output / 'LLM_RESULT.py').write_text('ROUTEMANAGER_ROWS = ' + repr(rows) + '\n' + template, encoding='utf-8')
    namespace = {'ROUTEMANAGER_ROWS': rows}
    exec(compile(template, str(output / 'LLM_RESULT.py'), 'exec'), namespace)
    scene_info, graph = helper.gen_scene_layout_info(namespace['root_scene']())
    # 保留原始 DSL 图供追溯；USD 使用未四舍五入的布局，避免毫米级量化。
    (output / 'scene_info.json').write_text(json.dumps(scene_info, ensure_ascii=False, indent=2))
    import networkx as nx
    nx.nx_agraph.write_dot(graph, str(output / 'graph.dot'))
    nx.nx_agraph.to_agraph(graph).draw(str(output / 'graph.svg'), prog='dot')
    serializer.ASSETS_PATH = str(ASSETS)
    objects = []
    for i, row in enumerate(rows):
        q = row['orientation_wxyz']
        objects.append({'id': 'prop_' + str(i), 'url': ASSETS_INDEX[row['asset_id']]['url'],
                        'translation': row['position_m'], 'rotation': [*q[1:], q[0]],
                        'scale': [1., 1., 1.]})
    raw_path = output / 'genie_scene.usda'
    serializer.gen_scene_usda(str(raw_path), objects)
    raw = Usd.Stage.Open(str(raw_path))
    # USD 的离线解析器没有 Kit 的 MDL 搜索路径；这些由 6.2 提供的标准着色器保留。
    dependencies = UsdUtils.ComputeAllDependencies(str(raw_path))[2]
    builtins = {'OmniPBR.mdl', 'OmniGlass.mdl', 'OmniSurface.mdl'}
    unresolved = [x for x in dependencies if x not in builtins]
    if unresolved:
        raise ValueError('Genie 资产存在未解析依赖：' + str(unresolved[:6]))
    # Flatten 解析完整资产后剥离物理/相机/灯光，只输出已有控制器外的背景层。
    flat = Usd.Stage.Open(raw.Flatten())
    removed = []
    for prim in list(flat.Traverse())[::-1]:
        path = str(prim.GetPath())
        kind = prim.GetTypeName()
        if ('Joint' in kind or kind in ('PhysicsScene', 'Camera') or 'Light' in kind
                or 'Particle' in kind or 'Physx' in kind):
            removed.append(path)
            flat.RemovePrim(path)
            continue
        prim.SetInstanceable(False)
        # 离线 usd-core 没有 Kit 的 Physx 插件类型注册；按元数据列表剥离，
        # 不能把 RemoveAPI(str) 的返回值误认为所有 schema 都已移除。
        authored = prim.GetMetadata('apiSchemas')
        schemas = set(prim.GetAppliedSchemas())
        if authored:
            schemas.update(authored.GetAppliedItems())
        keep = sorted(x for x in schemas if not x.startswith(('Physics', 'Physx', 'Newton')))
        if schemas:
            prim.SetMetadata('apiSchemas', Sdf.TokenListOp.CreateExplicit(keep))
        for prop in list(prim.GetProperties()):
            if prop.GetName().startswith(('physics:', 'physx', 'newton:')):
                prim.RemoveProperty(prop.GetName())
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render', 'proxy'])
    bounds = []
    root = flat.GetPrimAtPath('/World/Objects')
    for prim in root.GetChildren():
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        lo, hi = np.array(box.GetMin()), np.array(box.GetMax())
        if box.IsEmpty() or not np.isfinite(np.r_[lo, hi]).all() or max(hi - lo) > .65:
            raise ValueError('资产实际包络为空、非有限或超出背景尺寸上限：' + str(prim.GetPath()))
        # 每个物体独立落到 z=0；仅移动新背景物体，不碰已有场景。
        UsdGeom.Xformable(prim).AddTranslateOp(opSuffix='floor').Set((0., 0., float(-lo[2])))
        bounds.append({'path': str(prim.GetPath()), 'min': [*lo[:2], 0.],
                       'max': [*hi[:2], float(hi[2] - lo[2])]})
    for i, box in enumerate(bounds):
        for other in bounds[:i]:
            if np.all(np.array(box['max']) + .02 >= other['min']) and np.all(np.array(other['max']) + .02 >= box['min']):
                raise ValueError('生成的背景物体包络重叠，请更换种子或减少数量')
    # 把容器资产路径改为宿主路径；其它未解析外部路径不应静默丢材质。
    host_assets = os.environ['HOST_GENIE_ASSETS']
    layer = flat.GetRootLayer()
    def rewrite(path):
        if path.startswith(str(ASSETS) + '/'):
            return host_assets + path[len(str(ASSETS)):]
        if path.startswith('/') and not path.startswith(host_assets + '/'):
            raise ValueError('资产依赖超出 Genie 资产挂载：' + path)
        return path
    UsdUtils.ModifyAssetPaths(layer, rewrite)
    scene_path = output / 'scene.usdc'
    layer.Export(str(scene_path))
    return {'bounds': bounds, 'removed_nonvisual_prims': removed,
            'kit_shader_dependencies': [x for x in dependencies if x in builtins],
            'scene_file': 'scene.usdc', 'scene_sha256': hashlib.sha256(scene_path.read_bytes()).hexdigest()}


def run(request, output):
    import numpy as np
    sys.path[:0] = [str(SOURCE / 'source/data_collection'),
                    str(SOURCE / 'source/geniesim_generator/src'),
                    str(SOURCE / 'source/geniesim_generator/src/geniesim_generator'), '/opt']
    from geniesim_assets import ASSETS_INDEX, ASSETS_INDEX_HASH
    if request['operation'] == 'search':
        return {'candidates': catalogue(request['query'], request.get('limit', 40)),
                'asset_index_hash': ASSETS_INDEX_HASH, 'asset_count': len(ASSETS_INDEX)}
    seed = int(request['seed'])
    profile = request['layout_profile']
    candidates = catalogue(request['prompt'], 100)
    asset_ids = request.get('asset_ids')
    if not asset_ids:
        if len(candidates) < request['count']:
            raise ValueError('匹配资产不足，请更换关键词或指定资产列表')
        random.seed(seed)
        asset_ids = random.sample([x['asset_id'] for x in candidates[:40]], request['count'])
    if not 1 <= len(asset_ids) <= min(6, profile['max_objects']):
        raise ValueError('背景物体数量应为 1～6')
    for asset_id in asset_ids:
        item = ASSETS_INDEX.get(asset_id)
        if not item or item.get('has_joint') or item.get('has_articulation'):
            raise ValueError('只接受库内静态背景资产：' + str(asset_id))
        size = next((x['size'] for x in item['shapes'] if x['name'] == 'bbox'), None)
        if size is None or not np.isfinite(size).all() or min(size) <= 0 or max(size) > profile['max_object_extent_m']:
            raise ValueError('资产尺寸不符合背景范围：' + asset_id)
    rows = sample_layout(asset_ids, seed, profile)
    compiled = compile_scene(rows, seed, output)
    files = ['source/data_collection/client/layout/layout_generate.py',
             'source/data_collection/common/base_utils/transform_utils.py',
             'source/data_collection/client/agent/omniagent.py',
             'source/geniesim_generator/src/geniesim_generator/helper.py',
             'source/geniesim_generator/src/geniesim_generator/utils/usd.py']
    return {'schema_version': 'genie_scene_plan_v1', 'seed': seed, 'objects': rows,
            'prompt': request['prompt'], 'generation_method': request.get('generation_method', 'keyword_selection'),
            'layout_profile': profile, 'asset_index_hash': ASSETS_INDEX_HASH,
            'asset_count': len(ASSETS_INDEX), 'source_version': (SOURCE / 'VERSION').read_text().strip(),
            'source_files': {p: hashlib.sha256((SOURCE / p).read_bytes()).hexdigest() for p in files},
            'physics_enabled': False, 'scope': 'static_visual_background', **compiled}


if __name__ == '__main__':
    request_path, response_path = map(Path, sys.argv[1:3])
    with (response_path.parent / 'worker.log').open('w') as log, contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
        try:
            result = run(json.loads(request_path.read_text()), response_path.parent)
            response = {'ok': True, 'data': result}
        except Exception as error:
            traceback.print_exc()
            response = {'ok': False, 'error': str(error)}
    response_path.write_text(json.dumps(response, ensure_ascii=False, indent=2, default=lambda x: float(x)), encoding='utf-8')
    sys.exit(0 if response['ok'] else 1)
