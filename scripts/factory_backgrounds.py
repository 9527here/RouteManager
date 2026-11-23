"""NVIDIA轻量网格厂房；预览使用本地缓存，保留现有机器人与操作目标。"""
import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / 'outputs/view_randomization/nvidia_factories'
CODE_SHA256 = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
POLICY = {'clearance_m': .12, 'version': 4, 'source_type': 'nvidia_mesh_modules'}


def catalog():
    return json.loads((ROOT/'assets/backgrounds/factories.json').read_text())['scenes']


def select_scene(seed, selection='random'):
    scenes = sorted(catalog(), key=lambda row: row['id'])
    if selection == 'random':
        key = int(hashlib.sha256(('factory/'+str(seed)).encode()).hexdigest()[:16], 16)
        return copy.deepcopy(scenes[key % len(scenes)])
    for row in scenes:
        if row['id'] == selection:
            return copy.deepcopy(row)
    raise ValueError('未登记的工厂背景：' + str(selection))


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(4*1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


def compact_boxes(boxes):
    # 完全包含的小包络不会额外保护任何区域，去重保留完整的作业隔离区域。
    kept = []
    for i, row in enumerate(boxes):
        lo, hi = np.array(row['min']), np.array(row['max'])
        if not any(i != j and np.all(lo >= other['min']) and np.all(hi <= other['max'])
                   and (j < i or not (np.array_equal(lo, other['min']) and np.array_equal(hi, other['max'])))
                   for j, other in enumerate(boxes)):
            kept.append(row)
    return kept


def prepare_file(request_path):
    from scripts.nvidia_factory_assets import prepare
    return prepare(request_path)


def request_for_view(executor, seed, selection, camera):
    from scripts.genie_runtime import _protected, _idle
    from scripts.simscene_live import _checkpoint
    from pxr import UsdGeom
    stage = _idle(executor)
    row = select_scene(seed, selection)
    source = CACHE/'assets/manifest.json'
    if not source.is_file():
        raise ValueError('请先运行 python3 scripts/factory_backgrounds.py fetch 准备NVIDIA模块')
    protected, _ = _protected(executor)
    # 包含操作目标整件外观，不能只保护当前机器人碰撞体。
    cache = UsdGeom.BBoxCache(0, ['default', 'render', 'proxy'])
    for prim in stage.GetPrimAtPath('/World').GetChildren():
        if str(prim.GetPath()).startswith(('/World/ValveStation', '/World/Cabinet', '/World/L3Station',
                                          '/World/OperationPanel', '/World/PatrolCabinet')):
            box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if not box.IsEmpty():
                protected.append((str(prim.GetPath()), np.array(box.GetMin()), np.array(box.GetMax())))
    boxes = []
    for name, lo, hi in protected:
        prim = stage.GetPrimAtPath(name) if name.startswith('/') else None
        # 隐藏的导航触发体不是视觉遮挡；人物通道仍由独立NavMesh保护。
        if prim and any('Trigger' in schema for schema in prim.GetAppliedSchemas()):
            continue
        boxes.append({'path': name, 'min': np.asarray(lo).tolist(), 'max': np.asarray(hi).tolist()})
    boxes = compact_boxes(boxes)
    stat = source.stat()
    native = _checkpoint(executor)
    signature = hashlib.sha256(b''.join(native[k].tobytes() for k in sorted(native))).hexdigest()
    request = {'source': str(source), 'scene': row, 'seed':int(seed), 'camera': camera, 'protected': boxes,
               'source_stat': {'size': stat.st_size, 'mtime_ns': stat.st_mtime_ns},
               'policy': POLICY, 'compiler_sha256': sha256(ROOT/'scripts/nvidia_factory_assets.py'), 'catalog_sha256': sha256(ROOT/'assets/backgrounds/factories.json'),
               'runtime': {'stage': stage.GetRootLayer().identifier,
                           'session': stage.GetSessionLayer().identifier,
                           'native_sha256': signature, 'shapes': executor.articulation.num_shapes}}
    return request


def write_request(executor, options, path):
    from scripts.view_randomization import camera_info
    from scripts.genie_runtime import _idle
    current=getattr(executor,'_workcell_stop_epoch',0)
    if options.get('stop_epoch',current)!=current:
        raise InterruptedError('用户已停止，未准备或应用背景')
    request = request_for_view(executor, options['seed'], options.get('factory_id', 'random'),
                              camera_info(_idle(executor), options.get('camera_path') or '/OmniverseKit_Persp'))
    Path(path).write_text(json.dumps(request, ensure_ascii=False))


def prepared_for_view(executor, options, camera):
    from scripts.view_randomization import same_camera
    plan = json.loads(Path(options['factory_prepared']).read_text())
    expected = request_for_view(executor, options['seed'], options.get('factory_id', 'random'), camera)
    if (not same_camera(plan['camera'], expected.pop('camera'))
            or any(plan.get(key) != value for key, value in expected.items())
            or plan['implementation_sha256'] != CODE_SHA256):
        raise RuntimeError('背景准备期间相机、场景、机器人或目标已变化，请重新预览')
    if sha256(plan['scene_path']) != plan['scene_sha256']:
        raise RuntimeError('工厂背景数据缓存身份变化')
    return plan


def prepare_for_view(executor, seed, selection, camera):
    request = request_for_view(executor, seed, selection, camera)
    request_key = hashlib.sha256(json.dumps(request, sort_keys=True).encode()).hexdigest()
    directory = CACHE/'requests'/request_key
    directory.mkdir(parents=True, exist_ok=True)
    request_path = directory/'request.json'
    request_path.write_text(json.dumps(request, ensure_ascii=False))
    from scripts.nvidia_factory_assets import controller_python
    result = subprocess.run([controller_python(), str(Path(__file__).resolve()), 'prepare', str(request_path)],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=180, text=True)
    if result.returncode:
        raise RuntimeError('工厂背景准备失败：'+result.stderr[-1200:])
    return json.loads((directory/'result.json').read_text())


def _remote(code):
    import urllib.request,urllib.error,time
    url='http://127.0.0.1:'+os.environ.get('ROUTE_MANAGER_PORT','18765')+'/python'
    request=urllib.request.Request(url,json.dumps({'code':code}).encode(),headers={'Content-Type':'application/json'})
    for attempt in range(40):
        try:
            with urllib.request.urlopen(request,timeout=1200) as response:return response.read()
        except urllib.error.HTTPError as error:
            if error.code!=409 or attempt==39:raise
            time.sleep(.25)


def run_ui_job(job_path, status_path):
    """模块配置不占Kit主线程；挂载前复核快照，停止/移动相机后拒绝旧方案。"""
    import uuid
    import time
    started=time.monotonic()
    job = json.loads(Path(job_path).read_text())
    status_path = Path(status_path)
    def report(message, **fields):
        status_path.write_text(json.dumps({'message': message, **fields}, ensure_ascii=False))
    try:
        report('正在读取工厂背景视野与作业区', running=True)
        directory = CACHE/'ui_jobs'/uuid.uuid4().hex
        directory.mkdir(parents=True, exist_ok=True)
        request = directory/'request.json'
        options = job['index'] if job['command'] == 'view_randomize' else job['index']['genie']
        _remote(f'from scripts.factory_backgrounds import write_request;write_request(executor,{options!r},{str(request)!r})')
        report('正在配置本地NVIDIA网格模块', running=True)
        from scripts.nvidia_factory_assets import controller_python
        result = subprocess.run([controller_python(), str(Path(__file__).resolve()), 'prepare', str(request)], capture_output=True, text=True, timeout=90)
        if result.returncode:
            (directory/'prepare_error.log').write_text(result.stderr)
            message=result.stderr.strip().splitlines()[-1]
            raise RuntimeError(message.partition(': ')[2] or message)
        options['factory_prepared'] = str(directory/'result.json')
        if job['command'] == 'human_collection':
            job['index']['genie'] = options
        else:
            job['index'] = options
        report('正在核对现场并应用工厂背景', running=True)
        _remote(f"import sys;sys.path.insert(0,{str(ROOT/'scripts')!r});from workcell_plugin import action;"
               f"action(executor,{job['output']!r},{job['command']!r},{job['index']!r})")
        report('工厂背景已应用；请查看预览或采集反馈', running=False, ok=True,
               elapsed_s=time.monotonic()-started)
    except Exception as error:
        import urllib.error
        detail = error.read().decode() if isinstance(error, urllib.error.HTTPError) else str(error)
        status_path.with_suffix('.error.log').write_text(detail)
        try:detail=json.loads(detail).get('detail',detail)
        except (ValueError,AttributeError):pass
        report('背景操作未完成：'+detail[-1600:], running=False, ok=False)


def attach(stage, plan):
    from pxr import Usd, UsdGeom, UsdLux, UsdPhysics
    if sha256(plan['scene_path']) != plan['scene_sha256']:
        raise RuntimeError('工厂背景缓存身份变化')
    source = Usd.Stage.Open(plan['scene_path'])
    for prim in source.Traverse():
        if (any(s.startswith(('Physics', 'Physx', 'Newton')) for s in prim.GetAppliedSchemas())
                or prim.IsA(UsdGeom.Camera) or prim.IsA(UsdPhysics.Joint)
                or prim.IsA(UsdPhysics.Scene) or prim.HasAPI(UsdLux.LightAPI)
                or prim.GetTypeName() in ('Volume', 'OmniNuRecFieldAsset')):
            raise RuntimeError('工厂背景缓存含非视觉内容')
    namespace = '/World/CollectionViewRandomization/Factory_'+plan['scene_sha256'][:12]
    prim = UsdGeom.Xform.Define(stage, namespace).GetPrim()
    prim.SetActive(True)
    prim.GetReferences().AddReference(plan['scene_path'], '/Factory')
    UsdGeom.Imageable(prim).CreateVisibilityAttr().Set('inherited')
    return {**plan, 'namespace': namespace, 'hidden_original_visuals': []}


def clear_visual_layer(layer, pool):
    # 普通网格只替换自己的层，不读取或重新加载旧扫描。
    layer.Clear()


if __name__ == '__main__':
    sys.path.insert(0, str(ROOT))
    if len(sys.argv) == 2 and sys.argv[1] == 'fetch':
        from scripts.nvidia_factory_assets import controller_python
        raise SystemExit(subprocess.call([controller_python(), str(ROOT/'scripts/nvidia_factory_assets.py'), 'fetch']))
    elif len(sys.argv) == 3 and sys.argv[1] == 'prepare':
        prepare_file(sys.argv[2])
    elif len(sys.argv) == 4 and sys.argv[1] == 'ui-job':
        run_ui_job(sys.argv[2], sys.argv[3])
    else:
        raise SystemExit('用法：factory_backgrounds.py prepare request.json')
