"""胸口RGB采用用户CameraInfo；安装外参与其它通道独立保留。"""
import hashlib
import json
from pathlib import Path

import numpy as np


def apply(executor, info_file, output_dir):
    import omni.usd
    from pxr import UsdGeom, Gf, Sdf
    source = Path(info_file); raw = json.loads(source.read_text())
    assert raw['header']['frame_id'] == 'chest_camera_color_optical_frame'
    assert raw['distortion_model'] == 'rational_polynomial'
    w, h = int(raw['width']), int(raw['height']); k = np.asarray(raw['k']).reshape(3, 3)
    d = np.asarray(raw['d'], dtype=float); assert d.shape == (8,)
    assert (w, h) == (640, 480) and k[0, 0] > 0 and k[1, 1] > 0
    stage = omni.usd.get_context().get_stage(); stage.SetEditTarget(stage.GetSessionLayer())
    key = 'CAM-05/RGB'; record = executor._shell_camera_records[key]
    assert record['model'] == 'Gemini 335L'
    prim = stage.GetPrimAtPath(record['path']); assert prim.IsA(UsdGeom.Camera)
    before_local = {n: np.asarray(UsdGeom.Xformable(stage.GetPrimAtPath(r['path'])).GetLocalTransformation()).copy()
                    for n, r in executor._shell_camera_records.items()}
    cam = UsdGeom.Camera(prim); prefix = 'omni:lensdistortion:opencvPinhole:'
    # ROS rational_polynomial顺序k1,k2,p1,p2,k3,k4,k5,k6，对应USD的有理针孔模型。
    values = {'fx': float(k[0, 0]), 'fy': float(k[1, 1]), 'cx': float(k[0, 2]), 'cy': float(k[1, 2])}
    values.update(zip(['k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6'], map(float, d)))
    values.update(dict.fromkeys(['s1', 's2', 's3', 's4'], 0.))
    for field, value in values.items():
        attr = prim.GetAttribute(prefix + field); assert attr, field
        attr.Set(value)
    prim.GetAttribute(prefix + 'imageSize').Set(Gf.Vec2i(w, h))
    cam.GetFocalLengthAttr().Set(1.)
    cam.GetHorizontalApertureAttr().Set(float(w/k[0, 0])); cam.GetVerticalApertureAttr().Set(float(h/k[1, 1]))
    sensor = executor._shell_camera_sensors[key]
    sensor.render_product.GetResolutionAttr().Set(Gf.Vec2i(w, h)); sensor._resolution = (h, w)
    calibration = {'model': 'opencvPinhole_measured', 'measured': True, 'K': k.tolist(), 'dist': d.tolist(),
                   'distortion_model': raw['distortion_model'], 'resolution_wh': [w, h],
                   'source_type': '用户提供真机ROS CameraInfo', 'frame_id': raw['header']['frame_id'],
                   'stamp': raw['header']['stamp'], 'source_file': str(source),
                   'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
                   'rectification_R': np.asarray(raw['r']).reshape(3, 3).tolist(),
                   'projection_P': np.asarray(raw['p']).reshape(3, 4).tolist(),
                   'extrinsics_applied': False, 'scope': '内参/畸变已对齐；用户明确外参先不管，保持CAD挂载；不推断RGB-Depth外参'}
    record.setdefault('nominal_optics', record['optics'])
    record['optics'] = calibration; record['preview_resolution_wh'] = [w, h]
    rig = executor._shell_camera_rig['CAM-05']
    depth = executor._shell_camera_records.get('CAM-05/Depth')
    if depth:rig['depth_preview_resolution_wh'] = depth['preview_resolution_wh'].copy()
    else:rig.pop('depth_preview_resolution_wh',None)
    rig['preview_resolution_wh'] = [w, h]; rig['rgb_calibration'] = calibration
    prim.GetAttribute('routeManager:calibrated').Set(True)
    prim.GetAttribute('routeManager:resolution').Set(Gf.Vec2i(w, h))
    prim.GetAttribute('routeManager:intrinsicsSource').Set('user_camera_info')
    prim.CreateAttribute('routeManager:calibrationSourceSha256', Sdf.ValueTypeNames.String, custom=True).Set(calibration['source_sha256'])
    prim.CreateAttribute('routeManager:rosOpticalFrame', Sdf.ValueTypeNames.String, custom=True).Set(raw['header']['frame_id'])
    for name, value in [('cameraInfoK', k.reshape(-1)), ('cameraInfoD', d), ('cameraInfoR', raw['r']), ('cameraInfoP', raw['p'])]:
        prim.CreateAttribute('routeManager:' + name, Sdf.ValueTypeNames.DoubleArray, custom=True).Set(list(map(float, value)))
    for n, r in executor._shell_camera_records.items():
        assert np.array_equal(np.asarray(UsdGeom.Xformable(stage.GetPrimAtPath(r['path'])).GetLocalTransformation()), before_local[n]), n
    result = {'calibration': calibration, 'all_camera_mounts_preserved': True, 'depth_unchanged': True, 'exported': False}
    executor._shell_chest_rgb_calibration = result
    out = Path(output_dir); out.mkdir(parents=True, exist_ok=True)
    (out / 'chest_application.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    return result
