"""右腕D435手眼外参：使用经JSON采样与厂家MDH交叉核对的法兰定义。"""
import hashlib
import json
from pathlib import Path

import numpy as np


def apply(executor, calibration_file, audit_file, output_dir):
    import omni.usd
    from pxr import UsdGeom, UsdPhysics, Gf, Sdf
    stage = omni.usd.get_context().get_stage()
    source = Path(calibration_file); audit = json.loads(Path(audit_file).read_text())
    raw = json.loads(source.read_text())['result']
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    sample = audit['sample_check']; cad = audit['cad_check']
    assert digest == sample['source_json_sha256']
    assert sample['tcp_matches_mdh_flange_without_tool_offset']
    assert sample['samples'] == raw['num_samples'] == 20
    assert sample['translation_max_mm'] < .05 and sample['rotation_max_deg'] < .2
    assert cad['position_max_mm'] < 1.1 and cad['angle_max_deg'] < .1
    assert raw['pose_reference'] == 'tcp' and raw['binding']['camera_name'] == 'right_hand_camera'
    assert raw['mode'] == 'eye_in_hand' and raw['transform_semantics'].startswith('T_tcp_camera')
    key = 'CAM-07/RGB'; record = executor._shell_camera_records[key]
    assert record['model'] == 'D435' and record['preview_resolution_wh'] == [640, 480]
    assert record['optics']['measured'] and record['optics']['source_sha256'] == digest
    prim = stage.GetPrimAtPath(record['path']); assert prim.IsA(UsdGeom.Camera)
    parent = stage.GetPrimAtPath(record['parent_body'])
    assert parent.GetName() == 'right_arm_6_link'
    cache = UsdGeom.XformCache()
    parent_group_to_arm6 = cache.GetLocalToWorldTransform(prim.GetParent()) * cache.GetLocalToWorldTransform(parent).GetInverse()
    assert np.allclose(np.asarray(parent_group_to_arm6), np.eye(4), atol=1e-12)
    flange = np.asarray(cad['arm6_to_flange_column_matrix'])
    mount = next(p for p in stage.Traverse() if p.GetName() == 'right_arm_to_gripper_joint')
    assert np.allclose(UsdPhysics.Joint(mount).GetLocalPos0Attr().Get(), flange[:3, 3], atol=1e-8)
    # JSON X是OpenCV光学坐标(+Z前/+Y下)到TCP；USD Camera为-Z前/+Y上。
    # 此处不能求逆X，也不能省掉第六轴原点到法兰端面的67mm变换。
    tcp_to_optical = np.asarray(raw['X'], dtype=float)
    optical_to_usd = np.diag([1., -1., -1., 1.])
    local_column = flange @ tcp_to_optical @ optical_to_usd
    assert np.isclose(np.linalg.det(local_column[:3,:3]), 1., atol=1e-9)
    before = {k: np.asarray(UsdGeom.Xformable(stage.GetPrimAtPath(r['path'])).GetLocalTransformation()).copy()
              for k, r in executor._shell_camera_records.items()}
    old = before[key]
    stage.SetEditTarget(stage.GetSessionLayer())
    xf = UsdGeom.Xformable(prim); xf.ClearXformOpOrder()
    xf.MakeMatrixXform().Set(Gf.Matrix4d(local_column.T.tolist()))
    record.setdefault('cad_preview_local_matrix_row_major', old.tolist())
    record['local_matrix_row_major'] = local_column.T.tolist()
    result = {'applied': True, 'source_file': str(source), 'source_sha256': digest,
              'camera_name': record.get('name', key), 'camera_path': record['path'],
              'T_arm6_flange_column': flange.tolist(), 'T_flange_tcp_column': np.eye(4).tolist(),
              'T_tcp_camera_opencv_column': tcp_to_optical.tolist(),
              'T_opencv_usd_column': optical_to_usd.tolist(),
              'T_arm6_camera_usd_column': local_column.tolist(),
              'previous_local_row': old.tolist(),
              'translation_change_mm': float(np.linalg.norm(local_column[:3,3] - old.T[:3,3]) * 1000),
              'sample_definition_check': sample, 'cad_frame_position_max_difference_mm': cad['position_max_mm'],
              'handeye_translation_consistency_rms_mm': raw['consistency']['trans_rms_mm'],
              'scope': '仅右腕RGB应用T_tcp_camera；JSON采样支持TCP=厂家MDH法兰。保留CAD几何/轴线误差，非真机精度验收；深度内部外参尚无标定',
              'exported': False}
    record['extrinsics'] = result
    executor._shell_camera_rig['CAM-07']['rgb_handeye'] = result
    executor._shell_right_handeye_calibration = result
    prim.GetAttribute('routeManager:handEyeApplied').Set(True)
    prim.CreateAttribute('routeManager:extrinsicsSource', Sdf.ValueTypeNames.String, custom=True).Set('user_measured_handeye_tcp_to_camera')
    prim.CreateAttribute('routeManager:handEyeSourceSha256', Sdf.ValueTypeNames.String, custom=True).Set(digest)
    for name, value in [('arm6ToFlange', flange), ('flangeToCalibrationTcp', np.eye(4)),
                        ('calibrationTcpToCameraOptical', tcp_to_optical)]:
        prim.CreateAttribute('routeManager:' + name, Sdf.ValueTypeNames.Matrix4d, custom=True).Set(Gf.Matrix4d(value.T.tolist()))
    parent.CreateAttribute('routeManager:flangeFrame', Sdf.ValueTypeNames.Matrix4d, custom=True).Set(Gf.Matrix4d(flange.T.tolist()))
    parent.CreateAttribute('routeManager:calibrationTcpDefinition', Sdf.ValueTypeNames.String, custom=True).Set('JSON20组关节角/位姿核对：TCP=RM65-6FB-V厂家MDH法兰；非指垫中点或第六轴link原点')
    for k, r in executor._shell_camera_records.items():
        if k == key: continue
        assert np.array_equal(np.asarray(UsdGeom.Xformable(stage.GetPrimAtPath(r['path'])).GetLocalTransformation()), before[k]), k
    out = Path(output_dir); out.mkdir(parents=True, exist_ok=True)
    (out / 'application.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    return result
