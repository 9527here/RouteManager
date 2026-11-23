"""用户授权：左腕RGB复用右腕光学参数，并按对称安装镜像挂载。"""
import copy
import json
from pathlib import Path

import numpy as np


def apply(executor, output_dir):
    import omni.usd
    from pxr import UsdGeom, Gf, Sdf
    stage = omni.usd.get_context().get_stage()
    left = executor._shell_camera_records['CAM-06/RGB']
    right = executor._shell_camera_records['CAM-07/RGB']
    assert left['model'] == right['model'] == 'D435'
    assert right['optics']['measured'] and right['extrinsics']['applied']
    lp = stage.GetPrimAtPath(left['path']); rp = stage.GetPrimAtPath(right['path'])
    cache = UsdGeom.XformCache()
    for record, prim in [(left, lp), (right, rp)]:
        body = stage.GetPrimAtPath(record['parent_body'])
        group = cache.GetLocalToWorldTransform(prim.GetParent()) * cache.GetLocalToWorldTransform(body).GetInverse()
        assert np.allclose(np.asarray(group), np.eye(4), atol=1e-12)
    before = {key: np.asarray(UsdGeom.Xformable(stage.GetPrimAtPath(record['path'])).GetLocalTransformation()).copy()
              for key, record in executor._shell_camera_records.items()}
    executor._shell_left_wrist_before_mirror = copy.deepcopy(left)
    right_local = np.asarray(right['local_matrix_row_major']).T
    # 当前CAD左右腕局部坐标沿Y反射；同时翻转图像X轴以保持相机右手系。
    # 不能把det=-1的反射直接当Camera旋转，也不能只对平移Y取反。
    link_reflection = np.diag([1., -1., 1.])
    camera_reflection = np.diag([-1., 1., 1.])
    local = np.eye(4)
    local[:3,:3] = link_reflection @ right_local[:3,:3] @ camera_reflection
    local[:3,3] = link_reflection @ right_local[:3,3]
    assert np.isclose(np.linalg.det(local[:3,:3]), 1., atol=1e-10)
    assert np.allclose(local[:3,:3].T @ local[:3,:3], np.eye(3), atol=1e-10)
    stage.SetEditTarget(stage.GetSessionLayer())
    names = ['focalLength','horizontalAperture','verticalAperture','horizontalApertureOffset','verticalApertureOffset']
    names += [a.GetName() for a in rp.GetAttributes() if a.GetName().startswith('omni:lensdistortion:')]
    for name in names:
        value = rp.GetAttribute(name).Get()
        if value is not None:
            target = lp.GetAttribute(name); assert target, name
            target.Set(value)
    xf = UsdGeom.Xformable(lp); xf.ClearXformOpOrder()
    xf.MakeMatrixXform().Set(Gf.Matrix4d(local.T.tolist()))
    w, h = right['preview_resolution_wh']
    sensor = executor._shell_camera_sensors['CAM-06/RGB']
    sensor.render_product.GetResolutionAttr().Set(Gf.Vec2i(w,h)); sensor._resolution = (h,w)
    left.setdefault('cad_preview_local_matrix_row_major', before['CAM-06/RGB'].tolist())
    left.setdefault('nominal_optics', copy.deepcopy(left['optics']))
    optics = copy.deepcopy(right['optics'])
    optics.update(model='opencvPinhole_mirrored_reference', measured=False, derived=True,
                  source_type='用户授权复用右腕实测内参，非左腕单独实测',
                  source_camera=right['name'], user_confirmed='用户明确左右结构对称，左腕按照右腕设置')
    if 'reprojection_rms_px' in optics:
        optics['source_right_reprojection_rms_px'] = optics.pop('reprojection_rms_px')
    left.update(optics=optics, preview_resolution_wh=[w,h], local_matrix_row_major=local.T.tolist())
    result = {'applied':True, 'derived_from_right':True, 'independently_measured':False,
              'source_type':'用户授权按对称结构镜像右腕手眼', 'source_camera':right['name'],
              'source_sha256':right['optics']['source_sha256'],
              'T_arm6_camera_usd_column':local.tolist(),
              'source_right_local_column':right_local.tolist(),
              'link_reflection':link_reflection.tolist(), 'camera_handedness_correction':camera_reflection.tolist(),
              'previous_left_local_row':before['CAM-06/RGB'].tolist(),
              'scope':'两侧RGB统一K/D与640×480，左侧外参按右侧镜像推定；保留同一畸变模型，非左腕独立标定，非逐像素镜像图像处理',
              'exported':False}
    left['extrinsics'] = result
    rig = executor._shell_camera_rig['CAM-06']
    depth = executor._shell_camera_records.get('CAM-06/Depth')
    if depth:rig['depth_preview_resolution_wh'] = depth['preview_resolution_wh'].copy()
    else:rig.pop('depth_preview_resolution_wh',None)
    rig.update(preview_resolution_wh=[w,h], rgb_calibration=optics, rgb_handeye=result)
    for name, value in [('intrinsicsSource','mirrored_right_calibration_reference'),
                        ('extrinsicsSource','mirrored_right_handeye_reference'),
                        ('calibrationSourceSha256',right['optics']['source_sha256'])]:
        lp.CreateAttribute('routeManager:'+name,Sdf.ValueTypeNames.String,custom=True).Set(value)
    lp.CreateAttribute('routeManager:calibrationInherited',Sdf.ValueTypeNames.Bool,custom=True).Set(True)
    lp.GetAttribute('routeManager:calibrated').Set(False)
    lp.GetAttribute('routeManager:handEyeApplied').Set(True)
    lp.GetAttribute('routeManager:resolution').Set(Gf.Vec2i(w,h))
    lp.CreateRelationship('routeManager:calibrationSourceCamera',custom=True).SetTargets([rp.GetPath()])
    executor._shell_left_wrist_mirror = result
    for key, record in executor._shell_camera_records.items():
        if key == 'CAM-06/RGB':continue
        assert np.array_equal(np.asarray(UsdGeom.Xformable(stage.GetPrimAtPath(record['path'])).GetLocalTransformation()),before[key]),key
    cache.Clear()
    wl = np.asarray(cache.GetLocalToWorldTransform(lp)).T
    wr = np.asarray(cache.GetLocalToWorldTransform(rp)).T
    lb = np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(left['parent_body']))).T
    rb = np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(right['parent_body']))).T
    sagittal = np.diag([1.,-1.,1.]); center_y = .5*(lb[1,3]+rb[1,3])
    expected_position = sagittal @ wr[:3,3] + np.array([0.,2*center_y,0.])
    expected_rotation = sagittal @ wr[:3,:3] @ camera_reflection
    result['home_world_position_mirror_error_mm'] = float(np.linalg.norm(wl[:3,3]-expected_position)*1000)
    from scipy.spatial.transform import Rotation
    result['home_world_angle_mirror_error_deg'] = float(Rotation.from_matrix(wl[:3,:3] @ expected_rotation.T).magnitude()*180/np.pi)
    out = Path(output_dir); out.mkdir(parents=True,exist_ok=True)
    (out/'application.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    return result
