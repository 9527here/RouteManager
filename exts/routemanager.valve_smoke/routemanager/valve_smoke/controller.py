"""阀门实际开度驱动 Flow 烟雾的独立原生演示；不修改来源资产。"""
import json
import math
from pathlib import Path


class ValveSmokeLink:
    """UI只排队，更新事件内下发渐变驱动目标并读取 PhysX 实际转角。"""

    def __init__(self, joint_path, smoke_root, output, closed_deg=0., open_deg=90.):
        import omni.kit.app
        import omni.physx
        import omni.timeline
        import omni.usd
        from pxr import UsdGeom, UsdPhysics
        from .feedback import read_joint
        self.stage = omni.usd.get_context().get_stage()
        self.timeline = omni.timeline.get_timeline_interface()
        self.physx = omni.physx.get_physx_interface()
        self.joint = self.stage.GetPrimAtPath(joint_path)
        self.emitter = self.stage.GetPrimAtPath(smoke_root + '/flowEmitterSphere')
        self._read_joint = read_joint
        self._cache_type = UsdGeom.XformCache
        self.drive = UsdPhysics.DriveAPI.Get(self.joint, 'angular')
        self.closed_deg, self.open_deg = float(closed_deg), float(open_deg)
        if not all(math.isfinite(v) for v in (self.closed_deg, self.open_deg)) or abs(self.open_deg - self.closed_deg) < 1e-6:
            raise ValueError('开合角度映射无效')
        self.output = Path(output)
        self.pending = None
        # 重开面板只接续现有目标，不能暗中把已分闸的阀门送回零位。
        existing_target = self.drive.GetTargetPositionAttr().Get()
        self.target_deg = self.closed_deg if existing_target is None else float(existing_target)
        self.command_deg = self.target_deg
        self.actual_deg = None
        self.emission = max(0., min(1., float(self.emitter.GetAttribute('smoke').Get() or 0.) / 10.))
        self.last_time = None
        self.last_log_time = -1.
        self.records = []
        self.error = None
        self.window = None
        self._status_label = None
        owner = self.stage.GetPrimAtPath('/World/ValveSmokeDemo')
        config = owner.GetCustomDataByKey('valveSmokeBinding') or {}
        self.views = json.loads(config.get('views_json', '{}'))
        self.pending_view = None
        self.diffusion = []
        for item in json.loads(config.get('diffusion_json', '[]')):
            prim = self.stage.GetPrimAtPath(item['path'])
            if not prim:
                raise RuntimeError('弥漫烟雾源缺失：' + item['path'])
            peak = float(item['density'])
            state = max(0., min(1., float(prim.GetAttribute('smoke').Get() or 0.) / peak))
            self.diffusion.append({**item, 'prim': prim, 'state': state})
        self._subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._update, name='阀门开度与烟雾联动')
        self.show()

    def command(self, action):
        if action not in ('open', 'close', 'hold'):
            raise ValueError('未知阀门动作')
        self.pending = action

    def command_view(self, name):
        if name in self.views:
            self.pending_view = name

    def _update(self, _event):
        import omni.usd
        if omni.usd.get_context().get_stage() != self.stage:
            self.close()
            return
        if not self.timeline.is_playing():
            self.last_time = None
            self._set_status('已暂停；点击主窗口 ▶ 后可操作阀门')
            return
        now = float(self.timeline.get_current_time())
        dt = 0. if self.last_time is None else max(0., min(now - self.last_time, .1))
        self.last_time = now
        try:
            if self.pending_view:
                from pxr import Gf, UsdGeom
                from omni.kit.viewport.utility import get_active_viewport
                view = self.views[self.pending_view]
                camera = UsdGeom.Camera(self.stage.GetPrimAtPath(get_active_viewport().camera_path))
                matrix = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*view['eye']), Gf.Vec3d(*view['target']), Gf.Vec3d(0, 0, 1))
                UsdGeom.Xformable(camera).MakeMatrixXform().Set(matrix.GetInverse())
                camera.CreateHorizontalApertureAttr(36.)
                camera.CreateVerticalApertureAttr(20.25)
                camera.CreateFocalLengthAttr(view.get('focal_mm', 28.))
                self.pending_view = None
            info, _, _ = self._read_joint(self.stage, self.joint, self.physx, self._cache_type())
            actual = float(info['angle_deg_wrapped'])
            if not math.isfinite(actual) or info['anchor_gap_mm'] > 1.:
                raise RuntimeError('阀门物理反馈异常，已停止联动')
            self.actual_deg = actual
            if self.pending:
                action, self.pending = self.pending, None
                self.target_deg = self.open_deg if action == 'open' else self.closed_deg if action == 'close' else actual
                self.command_deg = actual
            # 演示转动速度为30°/s，仅对副本添加的演示Drive下发，不瞬移手轮。
            delta = max(-30. * dt, min(30. * dt, self.target_deg - self.command_deg))
            self.command_deg += delta
            self.drive.GetTargetPositionAttr().Set(self.command_deg)
            fraction = max(0., min(1., (actual - self.closed_deg) / (self.open_deg - self.closed_deg)))
            desired = fraction * fraction * (3. - 2. * fraction)
            # 烟量低通只随仿真时间推进；闭阀后停止新烟，已有体素仍自然耗散。
            alpha = 1. - math.exp(-dt / .45) if dt > 0. else 0.
            self.emission += alpha * (desired - self.emission)
            if fraction < .003 and self.emission < .003:
                self.emission = 0.
            self.emitter.GetAttribute('smoke').Set(10. * self.emission)
            self.emitter.GetAttribute('enabled').Set(self.emission > .0001)
            # 源速度与热浮升随开度缓变，避免合闸期间继续喷出无烟热气。
            self.emitter.GetAttribute('temperature').Set(10. * self.emission)
            upstream = self.emission
            for item in self.diffusion:
                blend = 1. - math.exp(-dt / item['delay_s']) if dt > 0. else 0.
                item['state'] += blend * (upstream - item['state'])
                if upstream < .001 and item['state'] < .001:
                    item['state'] = 0.
                item['prim'].GetAttribute('smoke').Set(item['density'] * item['state'])
                item['prim'].GetAttribute('enabled').Set(item['state'] > .0001)
                upstream = item['state']
            status = '合闸 · 烟雾逐渐消散' if fraction < .01 else '分闸 · 持续冒烟' if fraction > .99 else '阀门转动中'
            self._set_status(f'{status}    实际角度 {actual:.1f}°    出烟量 {self.emission:.0%}')
            self.error = None
            if now < self.last_log_time or now - self.last_log_time >= .1:
                self.records.append({'time_s': now, 'actual_deg': actual, 'target_deg': self.target_deg,
                                     'drive_target_deg': self.command_deg, 'open_fraction': fraction,
                                     'emission': self.emission, 'anchor_gap_mm': info['anchor_gap_mm']})
                self.last_log_time = now
                if len(self.records) > 18000:
                    self.records = self.records[-18000:]
        except Exception as exc:
            # 反馈异常只停出烟和目标推进，不能将异常误判为已合闸。
            self.error = str(exc)
            self.emitter.GetAttribute('enabled').Set(False)
            self._set_status('联动已停止：' + self.error)

    def _set_status(self, text):
        if self._status_label is not None:
            self._status_label.text = text

    def show(self):
        import omni.ui as ui
        self.window = ui.Window('阀门与烟雾联动', width=520, height=250 if self.views else 205)
        with self.window.frame:
            with ui.VStack(spacing=10, padding=12):
                ui.Label('阀门1 · 分闸冒烟 / 合闸消烟', height=25)
                ui.Label(f'演示映射：{self.closed_deg:g}°合闸，{self.open_deg:g}°分闸；可按实际定义调整。', height=22)
                with ui.HStack(height=36, spacing=8):
                    ui.Button('分闸（冒烟）', clicked_fn=lambda: self.command('open'))
                    ui.Button('合闸（消烟）', clicked_fn=lambda: self.command('close'))
                    ui.Button('停止转动', clicked_fn=lambda: self.command('hold'))
                self._status_label = ui.Label('等待物理反馈', height=40, word_wrap=True)
                if self.views:
                    with ui.HStack(height=32, spacing=8):
                        ui.Button('阀门近景', clicked_fn=lambda: self.command_view('close'))
                        ui.Button('工厂全景', clicked_fn=lambda: self.command_view('wide'))

    def snapshot(self):
        return {'actual_deg': self.actual_deg, 'target_deg': self.target_deg,
                'emission': self.emission, 'error': self.error,
                'playing': self.timeline.is_playing(), 'samples': len(self.records),
                'diffusion': [item['state'] for item in self.diffusion]}

    def save_log(self, filename='valve_smoke_feedback.json'):
        self.output.mkdir(parents=True, exist_ok=True)
        p = self.output / filename
        p.write_text(json.dumps({'mapping': {'closed_deg': self.closed_deg, 'open_deg': self.open_deg,
                                             'calibrated_to_hardware': False}, 'records': self.records},
                               ensure_ascii=False, indent=2))
        return str(p)

    def close(self, stop_emission=False, hold=False):
        if self._subscription is not None:
            self._subscription.unsubscribe()
        self._subscription = None
        import omni.usd
        if omni.usd.get_context().get_stage() == self.stage:
            if hold and self.actual_deg is not None and self.joint:
                self.drive.GetTargetPositionAttr().Set(self.actual_deg)
            if stop_emission and self.emitter:
                self.emitter.GetAttribute('smoke').Set(0.)
                self.emitter.GetAttribute('enabled').Set(False)
                for item in self.diffusion:
                    if item['prim']:
                        item['prim'].GetAttribute('smoke').Set(0.)
                        item['prim'].GetAttribute('enabled').Set(False)
        if self.window:
            self.window.destroy()
        self.window = None


def attach_current(output=None):
    """重新打开已保存的联动场景后恢复面板；场景元数据保存绑定路径与演示映射。"""
    import builtins
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError('请先打开阀门烟雾场景')
    root = stage.GetPrimAtPath('/World/ValveSmokeDemo')
    if not root:
        raise RuntimeError('当前场景没有阀门烟雾绑定')
    config = root.GetCustomDataByKey('valveSmokeBinding')
    if not config:
        raise RuntimeError('场景缺少阀门烟雾绑定配置')
    previous = getattr(builtins, '_valve_smoke_link', None)
    continuation = None
    if previous:
        if previous.stage == stage and str(previous.joint.GetPath()) == config['joint_path']:
            continuation = (previous.target_deg, previous.command_deg, previous.emission)
        previous.close()
    output = Path(output) if output else Path(stage.GetRootLayer().realPath).parent
    link = ValveSmokeLink(config['joint_path'], config['smoke_root'], output,
                          config['closed_deg'], config['open_deg'])
    if continuation is not None:
        link.target_deg, link.command_deg, link.emission = continuation
    builtins._valve_smoke_link = link
    return link

