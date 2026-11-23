"""在现有暂停服务挂载7路相机；CAD安装位与标称光学配置均明确记录来源。"""
import hashlib
import json
from pathlib import Path


def mount(executor, directory, start_rendering=False):
    import numpy as np
    import omni.usd
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    from isaacsim.sensors.experimental.rtx import RtxCamera, CameraSensor
    out = Path(directory); config = json.loads((out/'camera_config.json').read_text())
    name_plan = getattr(executor, '_shell_name_plan', None)
    if name_plan:
        from scripts.rename_shell_robot import remap_data
        config = remap_data(config, name_plan)
    stage = omni.usd.get_context().get_stage(); stage.SetEditTarget(stage.GetSessionLayer())
    assert not executor.world.is_playing(), '相机添加应在暂停阶段进行'
    root = stage.GetPrimAtPath('/World/H012Preview'); assert root

    def geometry_signature():
        h = hashlib.sha256(); count = 0
        for p in Usd.PrimRange(root):
            if '/Sensors/' in str(p.GetPath()) or p.GetName() == 'Sensors': continue
            if p.IsA(UsdGeom.Subset) or p.GetTypeName() in ('Material', 'Shader'): continue
            for a in p.GetAttributes():
                n = a.GetName()
                if not (n.startswith(('physics:', 'physx', 'newton:', 'drive:', 'state:', 'xformOp')) or n in (
                    'points', 'normals', 'faceVertexCounts', 'faceVertexIndices', 'extent',
                    'subdivisionScheme', 'primvars:normal', 'primvars:normals')): continue
                v = a.Get(); arr = np.asarray(v)
                h.update((str(p.GetPath())+'|'+n+'|'+str(a.GetTypeName())).encode())
                h.update(arr.tobytes() if arr.dtype.kind not in 'OUS' else repr(v).encode()); count += 1
        return {'sha256': h.hexdigest(), 'attributes': count}

    before = geometry_signature(); cache = UsdGeom.XformCache()
    cameras = {}; sensors = {}; records = {}; rigs = {}

    def world_camera_matrix(rig, point):
        if 'wrist_sign' in rig:
            parent = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(rig['body_path']))
            initial_forward = np.asarray(parent.TransformDir(Gf.Vec3d(0, rig['wrist_sign'], 0)))
            initial_up = np.asarray(parent.TransformDir(Gf.Vec3d(-1, 0, 0)))
            pitch = np.deg2rad(rig['pitch_deg'])
            forward = np.cos(pitch)*initial_forward+np.sin(pitch)*initial_up
            up = initial_up
        else:
            yaw, pitch = np.deg2rad([rig['yaw_deg'], rig['pitch_deg']])
            forward = np.array([np.cos(pitch)*np.cos(yaw), np.cos(pitch)*np.sin(yaw), np.sin(pitch)])
            up = np.array([0., 0., 1.])
        forward /= np.linalg.norm(forward); right = np.cross(forward, up); right /= np.linalg.norm(right)
        up = np.cross(right, forward)
        m = Gf.Matrix4d(1)
        for index, vector in enumerate([right, up, -forward]):m.SetRow(index, Gf.Vec4d(*vector, 0))
        m.SetRow(3, Gf.Vec4d(*point, 1))
        return m

    def optical_attributes(rig, fov):
        w, h = rig['preview_resolution_wh']
        if rig.get('fisheye'):
            radius = np.array([w*.5, h*.5, np.hypot(w*.5, h*.5)])
            theta = np.deg2rad([fov[0]*.5, fov[1]*.5, rig['nominal_diagonal_fov_deg']*.5])
            k = np.linalg.solve(np.column_stack([radius, radius**2, radius**3]), theta)
            r = np.linspace(0, radius[-1], 1000)
            assert np.min(k[0]+2*k[1]*r+3*k[2]*r*r) > 0, '标称鱼眼近似须单调'
            attrs = {'omni:lensdistortion:ftheta:nominalWidth': float(w),
                     'omni:lensdistortion:ftheta:nominalHeight': float(h),
                     'omni:lensdistortion:ftheta:opticalCenter': Gf.Vec2f(w*.5, h*.5),
                     'omni:lensdistortion:ftheta:maxFov': float(rig['nominal_diagonal_fov_deg']),
                     'omni:lensdistortion:ftheta:k0': 0., 'omni:lensdistortion:ftheta:k4': 0.}
            for i, value in enumerate(k, 1):attrs['omni:lensdistortion:ftheta:k'+str(i)] = float(value)
            return 'OmniLensDistortionFthetaAPI', attrs, {'model': 'ftheta', 'coefficients_rad_per_pixel_powers': k.tolist(),
                'note': '按标称H/V/D视场拟合的单调三阶F-theta近似，非厂家逐台标定'}
        fx, fy = w/(2*np.tan(np.deg2rad(fov[0]*.5))), h/(2*np.tan(np.deg2rad(fov[1]*.5)))
        attrs = {'omni:lensdistortion:opencvPinhole:imageSize': Gf.Vec2i(w, h)}
        for field, value in [('fx', fx), ('fy', fy), ('cx', w*.5), ('cy', h*.5)]:
            attrs['omni:lensdistortion:opencvPinhole:'+field] = float(value)
        for field in ['k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p1', 'p2', 's1', 's2', 's3', 's4']:
            attrs['omni:lensdistortion:opencvPinhole:'+field] = 0.
        return 'OmniLensDistortionOpenCvPinholeAPI', attrs, {'model': 'pinhole_nominal', 'K': [[fx, 0, w*.5], [0, fy, h*.5], [0, 0, 1]]}

    def add_camera(rig, stream, point, fov, capture=True, depth=False):
        name = rig['id']+'/'+stream
        path = rig['body_path']+'/Sensors/'+rig['id'].replace('-', '_')+'/'+stream
        schema, attrs, optics = optical_attributes(rig, fov)
        authoring = RtxCamera(path, tick_rate=0., schemas=[schema], attributes=attrs, reset_xform_op_properties=False)
        prim = stage.GetPrimAtPath(path); cam = UsdGeom.Camera(prim)
        parent = cache.GetLocalToWorldTransform(prim.GetParent())
        desired = world_camera_matrix(rig, point); local = desired*parent.GetInverse()
        xf = UsdGeom.Xformable(prim); xf.ClearXformOpOrder(); xf.MakeMatrixXform().Set(local)
        cam.CreateClippingRangeAttr(Gf.Vec2f(.005, 50.))
        cam.CreateFocalLengthAttr(1.)
        cam.CreateHorizontalApertureAttr(float(2*np.tan(np.deg2rad(min(fov[0], 170)*.5))))
        cam.CreateVerticalApertureAttr(float(2*np.tan(np.deg2rad(min(fov[1], 170)*.5))))
        prim.SetCustomDataByKey('routeManager:cameraModel', rig['model'])
        prim.SetCustomDataByKey('routeManager:mountSource', rig['mount_basis'])
        if capture:
            annotators = ['rgb']
            if depth:annotators.append('distance_to_image_plane')
            if rig['id'] in ('CAM-06', 'CAM-07') and stream == 'RGB':annotators.append('instance_id_segmentation')
            w, h = rig['preview_resolution_wh']
            sensors[name] = CameraSensor(authoring, resolution=(h, w), annotators=annotators)
            # 传感器对象可以常驻，渲染产品按需开启；默认不让十路产品同时占满GPU。
            if not start_rendering:sensors[name]._hydra_texture.hydra_texture.set_updates_enabled(False)
            # 构造器会统一像元比例；显式内参/鱼眼API仍以实际预览分辨率定义。
            for field, value in attrs.items():prim.GetAttribute(field).Set(value)
        cameras[name] = authoring
        records[name] = {'path': path, 'rig': rig['id'], 'stream': stream, 'model': rig['model'],
            'parent_body': rig['body_path'], 'local_matrix_row_major': np.asarray(local).tolist(),
            'world_matrix_row_major': np.asarray(desired).tolist(), 'preview_resolution_wh': rig['preview_resolution_wh'],
            'nominal_fov_hv_deg': fov, 'optics': optics, 'capture_enabled': capture}
        return path

    for rig in config['rigs']:
        primary = add_camera(rig, 'RGB', rig['world_anchor_m'], rig['nominal_fov_hv_deg'])
        streams = {'RGB': primary}
        actual = {k:v for k,v in rig.items() if not k.startswith('depth') and k!='right_eye_world_m'}
        rigs[rig['id']] = {**actual, 'streams': streams, 'available_streams':['RGB'], 'rgb_only':True}
    after = geometry_signature(); assert after == before, (before, after)
    executor._shell_camera_authoring = cameras; executor._shell_camera_sensors = sensors
    executor._shell_camera_rig = rigs; executor._shell_camera_records = records
    result = {'logical_rigs': len(rigs), 'camera_prims': len(records), 'live_sensor_products': len(sensors),
        'created_sensor_products': len(sensors), 'active_sensor_products': len(sensors) if start_rendering else 0,
        'rigs': rigs, 'cameras': records, 'source_config': config, 'preserved_geometry_physics': before,
        'after_geometry_physics': after, 'scope': 'CAD初始挂载+标称光学；服务内预览，未导出USD'}
    executor._shell_camera_manifest = result
    (out/'mount_manifest.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    executor._shell_rgb_only = True
    if not start_rendering:install_preview_budget(executor)
    return result


def install_panel(executor):
    import omni.kit.app
    import omni.ui as ui
    import omni.usd
    from omni.kit.viewport.utility import get_active_viewport
    from isaacsim.core.rendering_manager import ViewportManager
    from pxr import Gf, UsdGeom
    old = getattr(executor, '_h012_preview_window', None)
    if old is not None:old.visible = False
    adjusted = bool(getattr(executor, '_shell_head_adjusted', False))
    measured_right = bool(getattr(executor, '_shell_right_rgb_calibration', None))
    right_handeye = bool(getattr(executor, '_shell_right_handeye_calibration', None))
    measured_chest = bool(getattr(executor, '_shell_chest_rgb_calibration', None))
    mirrored_left = bool(getattr(executor, '_shell_left_wrist_mirror', None))
    window = ui.Window('灰色机身与七路相机', width=328, height=((510 if measured_right else 484) if adjusted else 426)+(26 if measured_chest else 0)+(26 if mirrored_left else 0))
    window.position_x = 14; window.position_y = 94
    executor._shell_camera_pending_view = None; executor._shell_camera_current_view = '整机'
    buttons = {}
    def request(key):executor._shell_camera_pending_view = key
    with window.frame:
        with ui.VStack(spacing=5):
            ui.Label('避障安装位预览 · 光学状态见下方' if adjusted else 'CAD安装位 · 标称视场初配', height=22)
            ui.Label('机身灰色／腕筒黑色／腕相机银色', height=22)
            if measured_right:ui.Label('右腕RGB：实测内外参640×480' if right_handeye else '右腕RGB：实测640×480；其余：标称', height=22)
            if measured_chest:ui.Label('胸口RGB：实测内参640×480，外参沿用', height=22)
            if mirrored_left:ui.Label('左腕RGB：右腕参数镜像参考640×480', height=22)
            buttons['整机'] = ui.Button('整机总览', height=27, clicked_fn=lambda: request('整机'))
            if adjusted:
                buttons['安装位'] = ui.Button('查看头部相机安装位', height=27, clicked_fn=lambda: request('安装位'))
            for id, rig in executor._shell_camera_rig.items():
                label = rig.get('display_name', id+' '+rig['label']+' '+rig['model'])
                key = id+'/RGB'; buttons[key] = ui.Button(label, height=27, clicked_fn=lambda k=key: request(k))
            ui.Label('仅七路彩色相机 · 默认按需取图', height=22)
            dynamic = getattr(executor, '_shell_camera_dynamic_result', None)
            if dynamic:ui.Label('动态检查：左右环视边缘仍有遮挡', height=22)
            else:ui.Label('头部待机视野复核通过' if adjusted else '头部开窗及后向立柱存在视场遮挡', height=22)
            if adjusted:ui.Label('新安装位需要配套支架 · USD已保存' if getattr(executor, '_shell_exported_delivery', None)
                                 else '新安装位需要配套支架，尚未导出', height=22)

    def update(_event):
        key = executor._shell_camera_pending_view
        if key is None:return
        executor._shell_camera_pending_view = None
        viewport = get_active_viewport()
        if key in ('整机', '安装位'):
            viewport.camera_path = getattr(executor,'_shell_review_camera_path','/OmniverseKit_Persp')
            width = int(getattr(executor, '_shell_viewport_width', 1920))
            viewport.resolution = (width, round(width*9/16))
            overview = UsdGeom.Camera(omni.usd.get_context().get_stage().GetPrimAtPath(str(viewport.camera_path)))
            overview.GetFocalLengthAttr().Set(29.); overview.GetHorizontalApertureAttr().Set(30.)
            ViewportManager.set_camera_view(str(viewport.camera_path), eye=[-1.5, -2.2, 1.85], target=[0, 0, .43])
            selected = [executor._shell_camera_records[id+'/RGB']['path'] for id in ('CAM-01','CAM-02','CAM-03','CAM-04')] if key == '安装位' else []
            omni.usd.get_context().get_selection().set_selected_prim_paths(selected, True)
        else:
            omni.usd.get_context().get_selection().set_selected_prim_paths([], False)
            record = executor._shell_camera_records[key]
            prim = omni.usd.get_context().get_stage().GetPrimAtPath(record['path'])
            # CameraSensor可把矩阵展开成translate/orient/scale，不能假定第一个op是矩阵。
            xf = UsdGeom.Xformable(prim); xf.ClearXformOpOrder()
            xf.MakeMatrixXform().Set(Gf.Matrix4d(*[
                value for row in record['local_matrix_row_major'] for value in row]))
            viewport.camera_path = record['path']
            # 视口只是审阅显示，使用高清渲染；Sensor产品及镜头imageSize仍按标定值。
            w, h = record['preview_resolution_wh']
            width = int(getattr(executor, '_shell_viewport_width', 1920))
            viewport.resolution = (width, round(width*h/w))
        executor._shell_camera_current_view = key
    executor._shell_camera_view_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
        update, name='七路相机预览切换')
    executor._shell_camera_window = window; executor._shell_camera_buttons = buttons


def install_service_access(executor):
    """现会话兼容原抓图入口；预览抓图不会触发World.reset或启动机械臂。"""
    import types
    import numpy as np
    previous_image = getattr(executor, '_shell_camera_previous_image', executor.get_camera_image)
    previous_specs = getattr(executor, '_shell_camera_previous_specs', executor.get_camera_specs)
    executor._shell_camera_previous_image = previous_image; executor._shell_camera_previous_specs = previous_specs
    aliases = {}
    roles = {'CAM-01': 'head_camera', 'CAM-02': 'head_left_camera', 'CAM-03': 'head_right_camera',
             'CAM-04': 'head_rear_camera', 'CAM-05': 'chest_camera', 'CAM-06': 'left_hand_camera', 'CAM-07': 'right_hand_camera'}
    for key, record in executor._shell_camera_records.items():
        if key not in executor._shell_camera_sensors:continue
        aliases[key] = key; aliases[record['path']] = key
        if record.get('name'):aliases[record['name']] = key
        for old_path in record.get('legacy_paths', []):aliases[old_path] = key
        if record['stream'] == 'RGB':
            aliases[record['rig']] = key; aliases[roles[record['rig']]] = key
            rig = executor._shell_camera_rig[record['rig']]
            if rig.get('name'):aliases[rig['name']] = key

    def get_image(self, prim_path):
        key = aliases.get(prim_path)
        if key is None:return previous_image(prim_path)
        sensor = self._shell_camera_sensors[key]
        rgb, _ = capture_sensor_cpu(self, sensor, ['rgb'])['rgb']
        return np.concatenate([rgb, np.full((*rgb.shape[:2], 1), 255, np.uint8)], axis=2)

    def get_specs(self):
        result = {}
        for id, rig in self._shell_camera_rig.items():
            record = self._shell_camera_records[id+'/RGB']
            result[roles[id]] = {'id': id, 'name': record.get('name', roles[id]),
                'display_name': record.get('display_name', rig['label']+' '+rig['model']),
                'model': rig['model'], 'prim': record['path'], 'prim_valid': True,
                'width': rig['preview_resolution_wh'][0], 'height': rig['preview_resolution_wh'][1],
                'native_resolution_wh': rig['native_resolution_wh'], 'parent_body': rig['body_path'],
                'optics': record['optics'], 'available_streams':['RGB'], 'depth_enabled':False,
                'depth_prim': None,
                'calibrated': bool(record['optics'].get('measured', False)),
                'rgb_calibrated': bool(record['optics'].get('measured', False)),
                'calibration_inherited': bool(record['optics'].get('derived', False)),
                'calibration_source': record['optics'].get('source_type', '型号标称近似'),
                'depth_calibrated': None,
                'handeye_applied': bool(record.get('extrinsics', {}).get('applied', False)),
                'extrinsics': record.get('extrinsics'),
                'mount_source': rig['mount_basis']}
        return result
    executor.get_camera_image = types.MethodType(get_image, executor)
    executor.get_camera_specs = types.MethodType(get_specs, executor)


def apply_confirmed_right_intrinsics(executor, calibration_file, directory):
    """只应用用户已确认设备及640×480图像尺寸的右腕RGB内参，不改变手眼安装外参。"""
    import numpy as np
    import omni.usd
    from pxr import UsdGeom, Gf
    source = Path(calibration_file)
    raw = json.loads(source.read_text(encoding='utf-8-sig'))
    intrinsics = raw['result']['intrinsics']; k = np.asarray(intrinsics['K'], dtype=float)
    distortion = list(map(float, intrinsics['dist'])); assert k.shape == (3, 3) and len(distortion) == 5
    assert raw['result']['binding']['camera_name'] == 'right_hand_camera'
    width, height = 640, 480
    key = 'CAM-07/RGB'; record = executor._shell_camera_records[key]
    stage = omni.usd.get_context().get_stage(); stage.SetEditTarget(stage.GetSessionLayer())
    prim = stage.GetPrimAtPath(record['path']); cam = UsdGeom.Camera(prim)
    before_pose = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(prim)).copy()
    values = {'fx': float(k[0, 0]), 'fy': float(k[1, 1]), 'cx': float(k[0, 2]), 'cy': float(k[1, 2]),
              'k1': distortion[0], 'k2': distortion[1], 'p1': distortion[2], 'p2': distortion[3], 'k3': distortion[4]}
    for field in ['k4', 'k5', 'k6', 's1', 's2', 's3', 's4']: values[field] = 0.
    for field, value in values.items():prim.GetAttribute('omni:lensdistortion:opencvPinhole:'+field).Set(value)
    prim.GetAttribute('omni:lensdistortion:opencvPinhole:imageSize').Set(Gf.Vec2i(width, height))
    cam.GetFocalLengthAttr().Set(1.)
    cam.GetHorizontalApertureAttr().Set(float(width/k[0, 0])); cam.GetVerticalApertureAttr().Set(float(height/k[1, 1]))
    sensor = executor._shell_camera_sensors[key]
    sensor.render_product.GetResolutionAttr().Set(Gf.Vec2i(width, height))
    sensor._resolution = (height, width)
    calibration = {'model': 'opencvPinhole_measured', 'measured': True, 'K': k.tolist(), 'dist': distortion,
        'distortion_model': 'opencv_brown_conrady', 'resolution_wh': [width, height],
        'source_file': str(source), 'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'source_type': '用户实测标定', 'user_confirmed': '右腕D435，标定图像640×480',
        'reprojection_rms_px': float(intrinsics['rms_px'])}
    record['optics'] = calibration; record['preview_resolution_wh'] = [width, height]
    rig = executor._shell_camera_rig['CAM-07']
    if 'CAM-07/Depth' in executor._shell_camera_records:rig['depth_preview_resolution_wh'] = [640, 360]
    else:rig.pop('depth_preview_resolution_wh',None)
    rig['preview_resolution_wh'] = [width, height]
    rig['rgb_calibration'] = calibration
    after_pose = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(prim))
    assert np.array_equal(after_pose, before_pose), '应用内参不可修改腕相机安装位置'
    result = {'calibration': calibration, 'extrinsics_unchanged': True, 'depth_intrinsics_unchanged': True,
        'scope': '仅右腕RGB实测K/D；未套用该JSON手眼外参，未复制给左腕或其它相机'}
    executor._shell_right_rgb_calibration = result
    out = Path(directory); (out/'right_rgb_calibration.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    executor._shell_camera_manifest['right_rgb_calibration'] = result
    (out/'adjusted_mount_manifest.json').write_text(json.dumps(executor._shell_camera_manifest, ensure_ascii=False, indent=2))
    install_service_access(executor)
    return result


def capture_sensor_cpu(executor, sensor, annotators, render=True):
    """仅在产品开启且产生新帧后复制CPU数据，停用产品后不读旧CUDA指针。"""
    import numpy as np
    texture = sensor._hydra_texture.hydra_texture
    previous = bool(texture.get_updates_enabled()); result = {}
    try:
        if render:
            sensor._data_ready = False; texture.set_updates_enabled(True)
            if not executor.world.is_playing():
                # 暂停时间轴后仅刷新视口不会推进SyntheticData图，必须显式触发
                # 零时间步捕获，否则annotator仍保留上次运行的旧输出指针。
                import omni.replicator.core as rep
                rep.orchestrator.step(delta_time=0.,pause_timeline=False)
                rep.orchestrator.step(delta_time=0.,pause_timeline=False)
            # 停用再启用时，drawable事件可能仍属于上一帧；至少跨过三次更新，
            # 避免has_data过早为真后读取到已释放的旧CUDA指针。
            for frame in range(8):
                executor.world.render()
                if frame >= 2 and sensor.has_data():break
        elif not previous:
            raise RuntimeError('不能读取停用渲染产品的旧缓冲')
        if not sensor.has_data():raise RuntimeError('按需相机尚未产生新帧')
        h, w = sensor.resolution
        for name in annotators:
            raw = sensor._annotators[name].get_data(device='cpu')
            info = raw.get('info', {}) if isinstance(raw, dict) else {}
            value = raw.get('data') if isinstance(raw, dict) else raw
            if hasattr(value, 'device') and str(value.device) != 'cpu':
                raise RuntimeError('按需取图必须使用CPU副本，不能复用停用产品的GPU缓冲')
            if hasattr(value, 'numpy'):value = value.numpy()
            array = np.array(value, copy=True)
            if name in ('rgb', 'rgba'):
                array = array.reshape(h, w, 4)
                if name == 'rgb':array = array[:, :, :3].copy()
            elif array.size == h*w:array = array.reshape(h, w)
            result[name] = (array, info)
    finally:
        if not previous:texture.set_updates_enabled(False)
    return result


def install_preview_budget(executor, fps=30):
    """单视口高清显示并限帧；Sensor本身的分辨率和标定保持独立。"""
    import time
    import types
    from omni.kit.viewport.utility import get_active_viewport
    runner = getattr(executor, '_shell_motion_check', None)
    if runner is not None and runner.running:return False
    base = getattr(executor, '_shell_idle_step_original', executor.step)
    executor._shell_idle_step_original = base; last = [0.]
    def step(self, render=None):
        if not self.world.is_playing():
            delay = last[0]+1./fps-time.monotonic()
            if delay > 0:time.sleep(delay)
            last[0] = time.monotonic(); return base(render=True)
        return base(render=render)
    executor.step = types.MethodType(step, executor)
    executor._shell_demand_render = True
    width = int(getattr(executor, '_shell_viewport_width', 1920))
    executor._shell_viewport_width = width
    get_active_viewport().resolution = (width, round(width*9/16))
    import carb
    import omni.appwindow
    carb.settings.get_settings().set_int('/rtx/post/dlss/execMode', 2)  # 质量档，避免低分辨率性能档的糊边
    window = omni.appwindow.get_default_app_window()
    if window is not None:window.resize(width, round(width*9/16))
    return True
