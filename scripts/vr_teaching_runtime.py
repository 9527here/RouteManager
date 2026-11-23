"""真实手柄输入在 Isaac 6.2 主线程重定向；只写接管侧的手臂/夹爪。"""
import copy
import json
import os
import subprocess
import time
import uuid
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import arm_kin
import gripper_model
from scripts.vr_input import PoseReceiver
from scripts.vr_retarget import Clutch, align, step_ik

ROOT = Path(__file__).resolve().parents[1]


class VRTeaching:
    def __init__(self, executor, port=63902, workspace_scale=.7, rotation=True, input_process=True):
        self.executor = executor
        self.scale = float(workspace_scale)
        if not .05 <= self.scale <= 1.5:
            raise ValueError('位移比例应为 0.05～1.5')
        self.rotation = bool(rotation)
        self.receiver = PoseReceiver(port).start()
        self.clutches = {side: Clutch(settle_s=.15) for side in ('left', 'right')}
        self.arms = {}
        self.owned = set()
        self.mapping = None
        self.enabled = False
        self.suspended = False
        self.message = '等待真实手柄输入；当前未接管机器人'
        self.metrics = {}
        self.session = None
        self.source_process = None
        self.recorder = None
        self.last_recording = getattr(executor, '_vr_last_recording', None)
        self.contact_body = None
        self.contact_options = [{'label': '自由空间（禁止接触物体）', 'body': None}]
        import omni.usd
        from pxr import UsdPhysics
        for prim in omni.usd.get_context().get_stage().Traverse():
            path = str(prim.GetPath())
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            label = None
            if 'wheel_link' in path and '/World/ValveStation' in path:
                index = '2' if '/ValveStation2/' in path else '3' if '/ValveStation3/' in path else '1'
                label = '阀门'+index+'：允许指垫接触手轮'
            elif '/World/Cabinet/' in path and any(name in path for name in ('Btn05', 'Knob01')):
                label = '动力柜：'+('按钮5' if 'Btn05' in path else '旋钮1')+' 指垫接触'
            if label:
                self.contact_options.append({'label': label, 'body': path})
        self.output = ROOT / 'outputs/vr_teaching_20261106' / uuid.uuid4().hex[:10]
        self.output.mkdir(parents=True, exist_ok=False)
        if input_process:
            try:
                self.start_source()
            except Exception:
                self.receiver.stop()
                raise

    def start_source(self):
        import socket
        try:
            with socket.create_connection(('127.0.0.1', 60061), timeout=.2):
                pass
        except OSError:
            raise RuntimeError('XRoboToolkit PC Service 尚未启动，请先运行 /opt/apps/roboticsservice/runService.sh') from None
        python = Path(os.environ.get('XR_TEACHING_PYTHON', '~/micromamba/envs/xr-robotics/bin/python')).expanduser()
        if not python.is_file():
            raise RuntimeError('找不到 XRoboToolkit Python 环境，请设置 XR_TEACHING_PYTHON')
        env = dict(os.environ)
        for key in ('PYTHONPATH', 'LD_LIBRARY_PATH', 'VIRTUAL_ENV', 'PYTHONHOME'):
            env.pop(key, None)
        with (self.output / 'sdk.log').open('ab') as log:
            self.source_process = subprocess.Popen([str(python), str(ROOT / 'scripts/vr_pose_source.py'),
                '--port', str(self.receiver.port)], env=env, stdout=log, stderr=log, start_new_session=True)

    def _input(self):
        packet, stats = self.receiver.snapshot()
        ready = bool(packet and packet['source_timestamp_ns'] > 0 and
                     stats['source_age_s'] < .25 and stats['frame_age_s'] < .25)
        return packet, stats, ready

    def _busy(self):
        e = self.executor
        station = getattr(e, '_l3_station', None)
        return bool(getattr(e, '_motion', None) or getattr(e, '_auto_pick', None) or
            getattr(e, '_base_cmd', None) or getattr(e, '_workcell_motion', None) or
            getattr(e, '_workcell_human_executing', False) or
            (station and (getattr(station, '_robot_busy', False) or getattr(station, 'queue', None) or station._approach_busy())))

    def enable(self, contact_body=None):
        import omni.usd
        from pxr import UsdGeom
        e = self.executor
        if self.enabled:
            raise RuntimeError('请先暂停当前示教，再重新对齐或更换接触范围')
        stage = omni.usd.get_context().get_stage()
        if UsdGeom.GetStageMetersPerUnit(stage) != 1. or UsdGeom.GetStageUpAxis(stage) != 'Z':
            raise RuntimeError('VR 示教要求米制 Z-up 场景，请先规范场景单位')
        if self._busy() or getattr(e, '_base_cmd', None) is not None:
            raise RuntimeError('请先结束动作和底盘走位，再接管示教')
        packet, _, ready = self._input()
        if not ready or not packet['head']['valid']:
            raise RuntimeError('尚无新鲜头显数据，请连接 XRoboToolkit 并打开 Tracking / Send')
        if not any(c['valid'] for c in packet['controllers'].values()):
            raise RuntimeError('未收到有效手柄位姿，请打开 Controller Tracking / Send')
        if any(c['grip'] > .5 for c in packet['controllers'].values()):
            raise RuntimeError('接管前请先松开两侧握把')
        art = e.articulation
        if art is None or not art._physics_view.check():
            raise RuntimeError('机器人或物理视图不可用')
        poses = e._link_pose_table()
        body = poses['base_link']
        self.mapping = align(packet['head']['pose'], Rotation.from_quat(np.roll(body[1], -1)).as_matrix())
        names = list(art.dof_names)
        q = np.asarray(art.get_joint_positions()).reshape(-1)
        limits = np.asarray(art.get_dof_limits()).reshape(-1, 2)
        speeds = np.asarray(art._physics_view.get_dof_max_velocities()).reshape(-1)
        self.arms = {}
        for side in ('left', 'right'):
            chain = arm_kin.load_chain(arm_kin.URDF, side+'_arm_base_link', side+'_gripper_base_link')
            joints = arm_kin.joint_names(chain)
            if any(name not in names for name in joints):
                raise RuntimeError('当前 URDF 与实际手臂关节不匹配：' + side)
            indices = [names.index(name) for name in joints]
            base = poses[side+'_arm_base_link']
            R_ab = Rotation.from_quat(np.roll(base[1], -1)).as_matrix()
            expected_p, expected_R = arm_kin.ee_world(chain, q[indices], R_ab, np.array(base[0]))
            flange = poses[side+'_gripper_base_link']
            R_f = Rotation.from_quat(np.roll(flange[1], -1)).as_matrix()
            if np.linalg.norm(expected_p-flange[0]) > .002 or np.linalg.norm(Rotation.from_matrix(expected_R @ R_f.T).as_rotvec()) > .035:
                raise RuntimeError('手臂 FK 与实测法兰不一致，请核对当前 URDF：' + side)
            leader = names.index(e._gripper_leader_for(side, names))
            self.arms[side] = {'chain': chain, 'indices': indices, 'limits': limits[indices],
                'speed': np.minimum(.8, np.where(speeds[indices] > 0, speeds[indices], .8)),
                'leader': leader, 'offset': None}
        from scripts.valve_safety import ValveSafety
        self.safety = ValveSafety(e, directory=self.output / ('geometry_'+uuid.uuid4().hex[:8]))
        if list(self.safety.model.names) != names:
            raise RuntimeError('碰撞模型与实际关节顺序不一致')
        if contact_body not in [item['body'] for item in self.contact_options]:
            raise ValueError('接触目标不属于当前已识别的操作刚体')
        contacts = []
        if contact_body:
            for pad_body in self.safety.model.data['bodies']:
                if pad_body.endswith(('_gripper_left_pad_link', '_gripper_right_pad_link')):
                    pair = tuple(sorted((pad_body, contact_body)))
                    contacts.append(list(pair))
            if not contacts:
                raise RuntimeError('当前碰撞模型中没有该目标的指垫接触对')
        self.contact_body = contact_body
        self.collision_kwargs = dict(environment_margin_m=.005, self_margin_m=.008,
                                     contact_penetration_m=.001, contact_pairs=contacts)
        report = self.safety.check_configuration(refresh=True, **self.collision_kwargs)
        if not report['safe']:
            (self.output/'blocked_initial.json').write_text(json.dumps(report, default=str, indent=2))
            raise RuntimeError('当前姿态未通过完整碰撞检查，请先退出接触或恢复安全姿态')
        self.stage_session = omni.usd.get_context().get_stage().GetSessionLayer().identifier
        self.session = packet['session']
        self.enabled = True
        self._record_control('active', packet['source'])
        self.owned.clear()
        self.robot_anchor = (np.asarray(body[0]).copy(), Rotation.from_quat(np.roll(body[1], -1)).as_matrix())
        self.last_time = float(e.world.current_time)
        for clutch in self.clutches.values():
            clutch.reset()
        self.message = '已对齐；先松开侧握，再按住接管对应手臂；B键停止'
        return self.status()

    def _hold(self):
        e = self.executor
        if (e.articulation is None or getattr(e.articulation, '_physics_view', None) is None
                or not e.articulation._physics_view.check()):
            return
        q = np.asarray(e.articulation.get_joint_positions()).reshape(-1)
        indices = []
        for side, clutch in self.clutches.items():
            if side in self.owned and side in self.arms:
                indices += self.arms[side]['indices'] + [self.arms[side]['leader']]
        if indices:
            e._set_joint_position_targets(q[indices].reshape(1, -1).astype(np.float32), joint_indices=indices)
            e.articulation.set_joint_velocity_targets(np.zeros((1, len(indices)), np.float32), joint_indices=indices)

    def _record_control(self, state, source=None):
        if self.recorder is None:
            return
        if source is None:
            packet = self.receiver.snapshot()[0]
            source = packet['source'] if packet else None
        known = source == 'xrobotoolkit_sdk'
        self.recorder.control('teleoperation' if known else 'unknown', state if known else 'unknown')

    def disable(self, message='已停止示教', hold=True, state='stopped'):
        self._record_control(state)
        if hold:
            self._hold()
        self.enabled = False
        for clutch in self.clutches.values():
            clutch.reset()
        self.owned.clear()
        self.message = message
        if self.recorder is not None:
            self.recorder.writer.event('control_state','vr',message,{'state':state})

    def set_suspended(self, value):
        self.suspended = bool(value)
        for clutch in self.clutches.values():
            clutch.reset()
        self.owned.clear()
        if value:
            self._record_control('stopped')

    def step(self):
        if not self.enabled:
            return
        e = self.executor
        if self.suspended or self._busy():
            for clutch in self.clutches.values():
                clutch.reset()
            self.owned.clear()
            self._record_control('stopped')
            self.message = '其它动作接管中；恢复后请重新松开/按住侧握'
            return
        import omni.usd
        if omni.usd.get_context().get_stage().GetSessionLayer().identifier != self.stage_session:
            self.disable('场景已切换，请重新接管', hold=False)
            return
        if not e.world.is_playing():
            self.disable('仿真已暂停，请重新接管', hold=False)
            return
        packet, _, ready = self._input()
        if not ready:
            self.disable('手柄数据超时/冻结，已保持当前位置', state='failed')
            return
        if any(c['stop'] for c in packet['controllers'].values()):
            self.disable('B键停止，已保持当前位置')
            return
        if packet['session'] != self.session:
            self.disable('输入进程已重连，请重新接管')
            return
        self._record_control('active', packet['source'])
        now = float(e.world.current_time)
        if now-self.last_time < 1/60-1e-9:
            return
        dt = min(.05, max(1/240, now-self.last_time))
        self.last_time = now
        poses = e._link_pose_table()
        body = poses['base_link']
        body_rotation = Rotation.from_quat(np.roll(body[1], -1)).as_matrix()
        if (np.linalg.norm(np.asarray(body[0])-self.robot_anchor[0]) > .02 or
                np.linalg.norm(Rotation.from_matrix(body_rotation @ self.robot_anchor[1].T).as_rotvec()) > .035):
            self.disable('底盘位姿已变化，请停稳后重新对齐接管')
            return
        q = np.asarray(e.articulation.get_joint_positions()).reshape(-1)
        candidate = q.copy()
        touched, metrics = [], {}
        try:
            for side, arm in self.arms.items():
                controller, clutch = packet['controllers'][side], self.clutches[side]
                was_active = clutch.anchor is not None
                flange = poses[side+'_gripper_base_link']
                R_f = Rotation.from_quat(np.roll(flange[1], -1)).as_matrix()
                if clutch.anchor is None:
                    pads = [poses[side+'_gripper_'+finger+'_pad_link'][0] for finger in ('left', 'right')]
                    arm['offset'] = R_f.T @ (np.mean(pads, axis=0)-flange[0])
                control_position = np.asarray(flange[0]) + R_f @ arm['offset']
                opening = gripper_model.fraction_for_leader(q[arm['leader']])
                target = clutch.update(controller, control_position, R_f, opening, self.mapping, self.scale)
                if target is None:
                    if was_active:
                        touched += arm['indices'] + [arm['leader']]
                    continue
                self.owned.add(side)
                base = poses[side+'_arm_base_link']
                R_ab = Rotation.from_quat(np.roll(base[1], -1)).as_matrix()
                proposed, info = step_ik(arm['chain'], q[arm['indices']], arm['limits'], R_ab,
                    np.asarray(base[0]), arm['offset'], target, dt, speed=arm['speed'], rotation=self.rotation)
                if info['position_error_m'] > .18 or (self.rotation and info['orientation_error_rad'] > 1.2):
                    raise RuntimeError('目标不可达或跟踪误差过大：'+side)
                candidate[arm['indices']] = proposed
                goal = gripper_model.leader_for_fraction(target[2])
                candidate[arm['leader']] = q[arm['leader']] + np.clip(goal-q[arm['leader']], -.7*dt, .7*dt)
                touched += arm['indices'] + [arm['leader']]
                metrics[side] = info
            if not touched:
                return
            for leader, followers in (e._mimic_map or {}).items():
                for index, multiplier in followers:
                    candidate[index] = candidate[leader]*multiplier
            self.safety.refresh()
            report = self.safety.check_path([q, candidate], **self.collision_kwargs)
            if not report['safe']:
                raise RuntimeError('手柄目标未通过碰撞/净空检查')
            e._set_joint_position_targets(candidate[touched].reshape(1, -1).astype(np.float32), joint_indices=touched)
            self.owned = {side for side, clutch in self.clutches.items() if clutch.anchor is not None}
            self.metrics = metrics
            self.message = '示教中：侧握接管，松开保持；B键停止'
        except Exception as error:
            self.disable('已保持：' + str(error), state='failed')

    def status(self):
        packet, stats, ready = self._input()
        return {'running': True, 'enabled': self.enabled, 'input_ready': ready, 'message': self.message,
            'input': stats, 'source': packet['source'] if packet else None,
            'controllers': packet['controllers'] if packet else {}, 'mapping': self.mapping.tolist() if self.mapping is not None else None,
            'metrics': copy.deepcopy(self.metrics), 'recording': self.recorder is not None,
            'contact_options': self.contact_options, 'contact_body': self.contact_body,
            'last_recording': self.last_recording, 'output': str(self.output),
            'source_process_exit': self.source_process.poll() if self.source_process else None,
            'base_control': '底盘由现有走位面板控制；示教不写轮子/升降/躯干/颈部目标'}

    def start_recording(self, camera_paths=()):
        if self.recorder is not None:
            raise RuntimeError('已有录制，请先保存或丢弃')
        from scripts.human_episode_recorder import HumanEpisodeRecorder
        import hashlib
        self.episode = self.output / ('episode_'+uuid.uuid4().hex[:10])
        recorder = HumanEpisodeRecorder(self.executor, self.episode, 'vr_demonstration', camera_paths=camera_paths)
        packet,_,ready = self._input()
        source = packet['source'] if packet else None
        meta = {'execution_mode': 'vr_teleoperation', 'instruction': '用左右手柄示教双臂和夹爪',
            'task_outcome': 'unlabeled', 'control_source': 'teleoperation' if source=='xrobotoolkit_sdk' else 'unknown',
            'control_state': ('active' if self.enabled and ready and not self.suspended else 'stopped')
                              if source=='xrobotoolkit_sdk' else 'unknown',
            'mapping_xr_to_world': self.mapping.tolist() if self.mapping is not None else None,
            'workspace_scale': self.scale, 'rotation_follow': self.rotation,
            'contact_body': self.contact_body, 'collision_policy': getattr(self,'collision_kwargs',None),
            'source': source, 'validation_only': source != 'xrobotoolkit_sdk',
            'controller_tracking_contract': 'SDK全局帧时钟和位姿有效性；未提供独立手柄跟踪标志'}
        if self.mapping is not None:
            meta.update(urdf_filename=Path(arm_kin.URDF).name,urdf_sha256=hashlib.sha256(Path(arm_kin.URDF).read_bytes()).hexdigest())
        self.receiver.begin_recording()
        try:
            recorder.start(metadata=meta)
        except BaseException:
            self.receiver.take_recorded(finish=True)
            raise
        self.recorder = recorder
        self.record_last_input = None
        self.episode = recorder.episode_path
        return {'episode_dir': str(recorder.root), 'episode_id':recorder.ep}

    def _drain_input(self, finish=False):
        packets,lost=self.receiver.take_recorded(finish=finish)
        if lost:
            self.recorder.problem(f'XR 原始输入缓冲溢出，丢失 {lost} 条', lost=lost)
        for stamp,packet in packets:
            elapsed=stamp-self.recorder.writer.origin
            if elapsed<0:
                continue
            if packet is None:
                self.recorder.problem('录制期间 XR 接收端丢弃输入', lost=1)
                continue
            previous=self.record_last_input
            if previous and previous['session']==packet['session'] and packet['seq']>previous['seq']+1:
                self.recorder.problem('同一 XR 输入会话的接收序号不连续')
            self.record_last_input=packet
            self.recorder.diagnostic('xr_received',packet,stamp=elapsed)

    def sample(self, rendered):
        if self.recorder is None:
            return
        self._drain_input()
        if self.recorder.sample(phase='vr_demonstration', rendered=rendered):
            packet,stats,_ = self._input()
            self.recorder.diagnostic('vr_input',dict(input=packet,freshness=stats,enabled=self.enabled,
                                                     metrics=self.metrics,sample_index=self.recorder.count-1))

    def finish_recording(self, interrupted=False, discard=False):
        if self.recorder is None:
            return {'status': 'not_recording'}
        rec = self.recorder
        if discard:
            self.receiver.take_recorded(finish=True)
            rec.discard()
            self.recorder = None
            return {'status':'discarded', 'episode_id':rec.ep}
        self._drain_input(finish=True)
        self.last_recording = rec.finish('interrupted' if interrupted else 'completed',
                                         result={'task_outcome':'unlabeled'})
        self.last_recording['episode_dir'] = str(rec.root)
        self.executor._vr_last_recording = copy.deepcopy(self.last_recording)
        self.recorder = None
        return self.last_recording

    def stop(self):
        self.disable()
        self.finish_recording(interrupted=True)
        self.receiver.stop()
        if self.source_process is not None and self.source_process.poll() is None:
            self.source_process.terminate()
            try:
                self.source_process.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                self.source_process.kill()
        return {'running': False, 'message': '示教已停止'}
