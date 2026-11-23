"""在传感器/Articulation初始化之前移除额外图像节点，保留七路主RGB。"""
import json
from pathlib import Path


def clone_sources(executor, state, robot_file, helper_file, output_dir):
    from pxr import Usd, UsdGeom
    # 在匿名完整副本真正删除Prim；不覆盖旧交付，也不留下仅隐藏的深度节点。
    robot_layer = Usd.Stage.Open(str(robot_file)).Flatten()
    robot = Usd.Stage.Open(robot_layer)
    removed = []
    for prim in list(robot.TraverseAll()):
        if not prim.IsA(UsdGeom.Camera):continue
        stream = prim.GetAttribute('routeManager:stream').Get()
        if stream != 'RGB':
            path = prim.GetPath(); removed.append(str(path)); assert robot.RemovePrim(path)
    assert len([p for p in robot.Traverse() if p.IsA(UsdGeom.Camera)]) == 7
    for prim in robot.Traverse():
        for rel in prim.GetRelationships():
            targets = rel.GetTargets()
            valid = [t for t in targets if not any(str(t).startswith(path) for path in removed)]
            if valid != targets:rel.SetTargets(valid)
    helper_layer = Usd.Stage.Open(str(helper_file)).Flatten()
    helper = Usd.Stage.Open(helper_layer)
    removed_helpers = []
    # 缓存的World/Studio祖先是over，默认Traverse会跳过其下所有未定义子树。
    for prim in list(helper.TraverseAll()):
        if prim.IsA(UsdGeom.Camera):
            path = prim.GetPath(); removed_helpers.append(str(path)); assert helper.RemovePrim(path)
    state['records'] = {key:record for key,record in state['records'].items() if record['stream']=='RGB'}
    assert len(state['records']) == 7
    for id,rig in state['rigs'].items():
        rig['streams'] = {'RGB': state['records'][id+'/RGB']['path']}
        rig['available_streams'] = ['RGB']; rig['rgb_only'] = True
        for name in list(rig):
            if name.startswith('depth') or name in ('right_eye_world_m',):rig.pop(name)
    executor._shell_rgb_source_layer = robot_layer
    executor._shell_rgb_helper_layer = helper_layer
    executor._shell_rgb_only = True
    executor._shell_review_camera_path = '/OmniverseKit_Persp'
    report = {'retained_robot_cameras':7,'retained_streams':['RGB'],
              'removed_robot_camera_paths':removed,'removed_studio_camera_paths':removed_helpers,
              'original_assets_modified':False,'exported':False}
    out=Path(output_dir);out.mkdir(parents=True,exist_ok=True)
    (out/'source_pruning.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    return robot_layer,helper_layer
