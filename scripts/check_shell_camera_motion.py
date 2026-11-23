"""在当前服务主线程真实步进PhysX，逐帧复核七路相机；不导出模型。"""
import json
import math
import re
import subprocess
import time
import traceback
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont


class CameraMotionCheck:
    def __init__(self, executor, directory):
        import omni.replicator.core as rep
        import omni.ui as ui
        from pxr import Gf
        self.ex = executor; self.world = executor.world; self.art = executor.articulation
        self.rep = rep; self.Gf = Gf; self.out = Path(directory); self.out.mkdir(exist_ok=True)
        self.names = list(self.art.dof_names); self.body_names = list(self.art.body_names)
        self.name_plan = getattr(executor, '_shell_name_plan', None)
        self.name_aliases = self.name_plan['names'] if self.name_plan else {}
        inverse = {new: old for old, new in self.name_aliases.items()}
        self.source_names = [inverse.get(n, n) for n in self.names]
        self.paths = list(self.art._physics_view.link_paths[0]); self.controlled = executor._shell_motion_controlled
        self.home = executor._shell_motion_home.copy(); self.target = self.home.copy()
        self.cfg = json.loads((self.out/'native_configuration.json').read_text())
        if self.name_plan:
            from scripts.rename_shell_robot import remap_data
            self.cfg = remap_data(self.cfg, self.name_plan)
        self.preflight = json.loads((self.out/'head_preflight.json').read_text())
        self.limits = np.array(self.cfg['limits']); self.plan = []; self.index = 0; self.tick_index = 0
        self.steps = 0; self.frames = 0; self.running = False; self.stop_requested = False
        self.capture_every_steps = 8; self.next_capture_step = 8; self.check_hz = 30
        self.render_on_demand = True; self.capture_schedule = []
        for id in ('CAM-01','CAM-02','CAM-03','CAM-04','CAM-05'):
            self.capture_schedule.extend(['CAM-06/RGB','CAM-07/RGB',id+'/RGB'])
        self.schedule_index = 0; self.latest_images = {}; self.latest_metrics = {}; self.latest_times = {}
        self.sampling_rates = {'wrists_hz':10,'head_and_chest_hz':2,'render_events_hz':30}
        for id, rig in executor._shell_camera_rig.items():
            key = id+'/RGB'; w,h = executor._shell_camera_records[key]['preview_resolution_wh']
            self.latest_images[key] = np.zeros((h,w,3), np.uint8)
            self.latest_metrics[key] = {'two_fingers_visible':False,'unseen':True}; self.latest_times[key] = -1.
        self.q = []; self.qd = []; self.poses = []; self.commands = []; self.times = []; self.phase_ids = []
        self.frame_rows = []; self.worst = {}; self.holds = []; self.frame_times = []
        self.font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', 17)
        self.error_log = open(self.out/'video_encoder.log', 'wb')
        self.encoder = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
            '-s', '1280x500', '-r', '30', '-i', '-', '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '22',
            '-pix_fmt', 'yuv420p', str(self.out/'seven_camera_motion.mp4')], stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL, stderr=self.error_log)
        self.original_step = executor.step; self.started_at = time.time()
        self.build_plan()
        self.window = ui.Window('相机动态检查', width=348, height=146)
        self.window.position_x = 14; self.window.position_y = 625
        with self.window.frame:
            with ui.VStack(spacing=6):
                self.phase_label = ui.Label('准备运行', height=26)
                self.state_label = ui.Label('固定基座空载 · 按需逐路渲染', height=24)
                self.visibility_label = ui.Label('检查头部遮挡与腕部双指', height=24)
                ui.Button('停止本次检查', height=30, clicked_fn=self.request_stop)

    def request_stop(self):
        self.stop_requested = True

    def joint_index(self, source_name):
        return self.names.index(self.name_aliases.get(source_name, source_name))

    def build_plan(self):
        last = self.home.copy()
        def segment(label, seconds, goal=None):
            nonlocal last
            goal = last.copy() if goal is None else np.asarray(goal).copy()
            assert np.all(goal >= self.limits[:, 0]-.0001) and np.all(goal <= self.limits[:, 1]+.0001), label
            self.plan.append({'label': label, 'steps': round(seconds*240), 'start': last.copy(), 'goal': goal.copy()})
            last = goal
        def head(yaw=0., pitch=0.):
            q = self.home.copy(); q[self.joint_index('tn__TBJOINT_qA')] = math.radians(yaw)
            q[self.joint_index('tn__TBFYJOINT_pD')] = math.radians(pitch); return q
        def grip(q, angle):
            q = q.copy()
            for name, term in self.cfg['software_mimic'].items():q[self.names.index(name)] = angle*term['multiplier']
            return q
        self.grip_goal = grip
        segment('正常重力静止保持', 1.8)
        segment('头部偏航正向', 1.6, head(self.preflight['head_yaw_positive_deg'])); segment('偏航正向停稳', .4)
        segment('头部偏航反向', 2.4, head(-self.preflight['head_yaw_negative_deg'])); segment('偏航反向停稳', .4)
        segment('头部偏航回中', 1.4, self.home); segment('头部回中停稳', .4)
        segment('头部下俯', 1.2, head(0., self.preflight['head_pitch_down_deg'])); segment('下俯停稳', .4)
        segment('头部上仰', 1.5, head(0., -self.preflight['head_pitch_up_deg'])); segment('上仰停稳', .4)
        segment('头部俯仰回中', 1.2, self.home); segment('俯仰回中停稳', .4)
        for axis in range(1, 7):
            q = self.home.copy()
            for i, name in enumerate(self.source_names):
                if re.match(r'tn__[YZ]'+str(axis)+r'JOINT_', name):q[i] += math.radians(10.)*(-1 if name.startswith('tn__Z') else 1)
            segment(f'双臂第{axis}轴镜像运动', .8, q); segment(f'第{axis}轴到位', .25)
            segment(f'双臂第{axis}轴回位', .8, self.home); segment(f'第{axis}轴停稳', .25)
        segment('夹爪半开', .6, grip(self.home, .35)); segment('夹爪半开停稳', .35)
        segment('夹爪全开', .6, grip(self.home, .7)); segment('夹爪全开停稳', .5)
        segment('夹爪闭合', .8, self.home); segment('夹爪闭合停稳', .4)
        for yaw, arm_delta, opening, label in [(10., 10., .7, '头臂与夹爪同时运动'), (-10., -10., 0., '头臂反向与夹爪闭合')]:
            q = head(yaw, 5.)
            for axis, delta in [(2, arm_delta), (3, -arm_delta*.5)]:
                for i, name in enumerate(self.source_names):
                    if re.match(r'tn__[YZ]'+str(axis)+r'JOINT_', name):q[i] += math.radians(delta)*(-1 if name.startswith('tn__Z') else 1)
            segment(label, 1.8, grip(q, opening)); segment(label+'停稳', .4)
        segment('全身回待机', 1.8, self.home); segment('最终停稳', 1.2)
        public = [{**row, 'start': row['start'].tolist(), 'goal': row['goal'].tolist()} for row in self.plan]
        (self.out/'motion_plan.json').write_text(json.dumps({'duration_s': sum(x['steps'] for x in self.plan)/240.,
            'physics_hz': 240, 'camera_check_hz': 30, 'segments': public, 'scope': '固定基座空载、限位及头部净空内的指定动作，不是全范围验收'}, ensure_ascii=False, indent=2))

    def body_matrix(self, pose):
        m = self.Gf.Matrix4d().SetRotate(self.Gf.Quatd(float(pose[6]), self.Gf.Vec3d(*map(float, pose[3:6]))))
        m.SetRow(3, self.Gf.Vec4d(*map(float, pose[:3]), 1)); return m

    def start(self):
        self.running = True; self.world.play(); self.time_zero = float(self.world.current_time)
        self.write_progress('running')

    def tick(self):
        if self.stop_requested:self.finish('stopped');return
        if getattr(self, 'performance_paused', False):
            self.original_step(render=True); return
        if not self.world.is_playing():self.finish('stopped');return
        if self.index >= len(self.plan):self.finish('complete');return
        segment = self.plan[self.index]; self.tick_index += 1
        u = self.tick_index/segment['steps']; smooth = u*u*(3.-2.*u)
        self.target = segment['start']+(segment['goal']-segment['start'])*smooth
        self.art.set_joint_position_targets(self.target[self.controlled].reshape(1, -1), joint_indices=self.controlled)
        self.world.step(render=False, update_fabric=True); self.steps += 1
        q = np.asarray(self.art.get_joint_positions()).reshape(-1).copy()
        velocity = np.asarray(self.art.get_joint_velocities()).reshape(-1).copy()
        poses = np.asarray(self.art._physics_view.get_link_transforms()[0]).copy()
        if not np.isfinite(q).all() or not np.isfinite(poses).all():raise RuntimeError('物理反馈出现非有限值')
        if np.max(np.maximum(self.limits[:, 0]-q, q-self.limits[:, 1])) > .02:raise RuntimeError('实际关节超限')
        yaw = math.degrees(q[self.joint_index('tn__TBJOINT_qA')])
        pitch = math.degrees(q[self.joint_index('tn__TBFYJOINT_pD')])
        if yaw < -self.preflight['head_yaw_negative_deg']-.5 or yaw > self.preflight['head_yaw_positive_deg']+.5 or pitch < -self.preflight['head_pitch_up_deg']-.5:
            raise RuntimeError('头部反馈越过本次几何净空测试范围，已暂停')
        self.q.append(q); self.qd.append(velocity); self.poses.append(poses); self.commands.append(self.target.copy())
        self.times.append(float(self.world.current_time)); self.phase_ids.append(self.index)
        if self.steps >= self.next_capture_step:
            self.capture(poses, q); self.next_capture_step = self.steps+self.capture_every_steps
        if self.tick_index >= segment['steps']:
            error = np.abs(q-self.target)
            if np.allclose(segment['start'], segment['goal']):self.holds.append({'phase': segment['label'], 'q_error_rad_m': error.tolist()})
            self.index += 1; self.tick_index = 0

    def capture(self, poses, q):
        schedule = getattr(self, 'capture_schedule', None)
        if schedule:
            delay = getattr(self, 'capture_wall_start', 0.)+1/30.-time.monotonic()
            if delay > 0:time.sleep(delay)
            self.capture_wall_start = time.monotonic()
        before = float(self.world.current_time)
        demand = bool(getattr(self, 'render_on_demand', False))
        live_wrist = bool(getattr(self, 'live_wrist_mode', False))
        if live_wrist:self.world.render()
        elif not demand:self.rep.orchestrator.step(delta_time=0., pause_timeline=False)
        # 完成一次渲染后读取真实CameraParams；仅在渲染姿态仍落后时补一帧。
        # 不用固定重复渲染三次，保持同一物理时刻的数据同步并减少空转。
        stale = False
        for key, ann in ([] if demand else self.ex._shell_motion_camera_params.items()):
            view = np.asarray(ann.get_data()['cameraViewTransform']).reshape(4,4)
            rendered = np.linalg.inv(view); record = self.ex._shell_camera_records[key]
            body = self.body_matrix(poses[self.paths.index(record['parent_body'])])
            local = self.Gf.Matrix4d(*[v for r in record['local_matrix_row_major'] for v in r]); expected = np.asarray(local*body)
            if np.linalg.norm(rendered[3,:3]-expected[3,:3]) > .0005 or np.max(np.abs(rendered[:3,:3]-expected[:3,:3])) > .001:
                stale = True; break
        if stale and not demand:self.rep.orchestrator.step(delta_time=0., pause_timeline=False)
        if abs(float(self.world.current_time)-before) > 1e-8:raise RuntimeError('捕图推进了物理时钟')
        after_q = np.asarray(self.art.get_joint_positions()).reshape(-1)
        if np.max(np.abs(after_q[self.controlled]-q[self.controlled])) > .00001:raise RuntimeError('捕图期间原生关节状态发生步进')
        phase = self.plan[self.index]['label']; row = {'time': before, 'phase': phase, 'frame': self.frames, 'cameras': {}}
        mosaic = Image.new('RGB', (1280, 500), '#172331'); draw = ImageDraw.Draw(mosaic)
        draw.text((12, 9), f'相机动态检查 | {phase} | 仿真 {self.steps/240:.2f}s | 固定基座空载', font=self.font, fill='white')
        data_images = {}
        if live_wrist:
            keys = ['CAM-06/RGB','CAM-07/RGB']
            segment = self.plan[self.index]
            if np.allclose(segment['start'],segment['goal']) and self.index not in self.keyframes_checked:
                keys += [id+'/RGB' for id in ('CAM-01','CAM-02','CAM-03','CAM-04','CAM-05')]
                self.keyframes_checked.add(self.index)
        elif schedule:
            keys = [schedule[self.schedule_index%len(schedule)]]; self.schedule_index += 1
        else:keys = [id+'/RGB' for id in self.ex._shell_camera_rig] if demand else list(self.ex._shell_camera_sensors)
        for number, key in enumerate(keys):
            sensor = self.ex._shell_camera_sensors[key]
            texture = sensor._hydra_texture.hydra_texture
            try:
                if demand:
                    continuous = live_wrist and key in ('CAM-06/RGB','CAM-07/RGB')
                    data = self.ex._shell_capture_sensor_cpu(self.ex,sensor,['rgb','instance_id_segmentation','distance_to_camera'],render=not continuous)
                    image,_ = data['rgb']; ids,meta = data['instance_id_segmentation']; d,_ = data['distance_to_camera']
                    ids = ids.reshape(image.shape[:2]); d = d.reshape(image.shape[:2])
                else:
                    rgb, _ = sensor.get_data('rgb'); seg, meta = sensor.get_data('instance_id_segmentation'); distance, _ = sensor.get_data('distance_to_camera')
                    if rgb is None or seg is None or distance is None:raise RuntimeError('相机数据未就绪：'+key)
                    image = rgb.numpy(); ids = seg.numpy().reshape(image.shape[:2]); d = distance.numpy().reshape(image.shape[:2])
            finally:
                if demand and not (live_wrist and key in ('CAM-06/RGB','CAM-07/RGB')):texture.set_updates_enabled(False)
            labels = meta.get('idToLabels', {}); counts = dict(zip(*np.unique(ids, return_counts=True)))
            record = self.ex._shell_camera_records[key]; rig = record['rig']
            head_keys = [int(k) for k, value in labels.items() if '/TB/TBFY/' in str(value) or '/TB/TB/' in str(value)
                         or '/head_yaw_link/head_link/' in str(value) or '/head_yaw_link/TB/' in str(value)]
            pillar_keys = [int(k) for k, value in labels.items() if str(value) == '/World/H012Preview/Geometry/base_link/base_link/base_link']
            own_keys = [int(k) for k, value in labels.items() if '/XBXJ/' in str(value) or '/chest_camera_link/' in str(value)]
            bad = np.zeros(ids.shape, bool)
            head_fraction = 0.; pillar_fraction = 0.
            if rig in ('CAM-01','CAM-02','CAM-03','CAM-04'):
                head_mask = np.isin(ids, head_keys)
                pillar_mask = np.isin(ids, pillar_keys) & np.isfinite(d) & (d < .65)
                head_fraction = float(head_mask.mean()); pillar_fraction = float(pillar_mask.mean())
                bad = head_mask | pillar_mask
            elif rig == 'CAM-05':bad = np.isin(ids, own_keys)
            camera = {'mean_rgb': float(image.mean()), 'obstruction_fraction': float(bad.mean()),
                      'center_blocked': bool(bad[ids.shape[0]//2, ids.shape[1]//2]),
                      'head_shell_fraction': head_fraction, 'near_pillar_fraction': pillar_fraction}
            if rig in ('CAM-06', 'CAM-07'):
                side = 'left' if rig == 'CAM-06' else 'right'; fingers = {}
                for finger in ('left', 'right'):
                    pattern = side+'_gripper_'+finger+'_'
                    keys = [int(k) for k,v in labels.items() if pattern in str(v)]
                    pads = [int(k) for k,v in labels.items() if pattern+'pad_link' in str(v)]
                    fingers[finger] = {'pixels': int(sum(counts.get(k,0) for k in keys)), 'pad_pixels': int(sum(counts.get(k,0) for k in pads))}
                camera['fingers'] = fingers
                camera['two_fingers_visible'] = all(x['pixels'] > 100 and x['pad_pixels'] > 0 for x in fingers.values())
            if key in self.ex._shell_motion_camera_params:
                parameters = self.ex._shell_motion_camera_params[key].get_data()
                rendered = np.linalg.inv(np.asarray(parameters['cameraViewTransform']).reshape(4,4))
                body = self.body_matrix(poses[self.paths.index(record['parent_body'])])
                local = self.Gf.Matrix4d(*[v for r in record['local_matrix_row_major'] for v in r]); expected = np.asarray(local*body)
                camera['render_pose_position_error_m'] = float(np.linalg.norm(rendered[3,:3]-expected[3,:3]))
                camera['render_pose_rotation_matrix_error'] = float(np.max(np.abs(rendered[:3,:3]-expected[:3,:3])))
                if camera['render_pose_position_error_m'] > .03:raise RuntimeError('相机未跟随原生连杆反馈：'+key)
            row['cameras'][key] = camera; data_images[key] = image
            score = camera['obstruction_fraction']
            if 'two_fingers_visible' in camera:score = 1./max(1., min(x['pad_pixels'] for x in camera['fingers'].values()))
            if key not in self.worst or score > self.worst[key]['score']:
                self.worst[key] = {'score': score, 'frame': self.frames, 'time': before, 'phase': phase, 'metrics': camera}
                Image.fromarray(image).save(self.out/(key.replace('/','_')+'_worst.png'))
        if schedule:
            self.latest_images.update(data_images); self.latest_metrics.update(row['cameras'])
            self.latest_times.update({key:before-self.time_zero for key in keys})
            data_images = self.latest_images
        for number, id in enumerate(self.ex._shell_camera_rig):
            key = id+'/RGB'; image = Image.fromarray(data_images[key]); image.thumbnail((320, 200), Image.Resampling.BILINEAR)
            x = (number%4)*320; y = 42+(number//4)*224
            label = id+' '+self.ex._shell_camera_rig[id]['label']
            if schedule:label += (f' t={self.latest_times[key]:.2f}s' if self.latest_times.get(key,-1)>=0 else ' 等待采样')
            draw.text((x+8, y+2), label, font=self.font, fill='white')
            mosaic.paste(image, (x+(320-image.width)//2, y+23+(200-image.height)//2))
        x, y = 3*320+10, 42+224+10
        draw.text((x,y), f'原生物理步：{self.steps}',font=self.font,fill='white')
        draw.text((x,y+29), f'偏航：{math.degrees(q[self.joint_index("tn__TBJOINT_qA")]):.2f}°', font=self.font,fill='white')
        draw.text((x,y+58), f'俯仰：{math.degrees(q[self.joint_index("tn__TBFYJOINT_pD")]):.2f}°', font=self.font,fill='white')
        frequency = '双腕30Hz / 其他关键帧' if live_wrist else '腕10Hz / 头胸2Hz' if schedule else f'图像{getattr(self,"check_hz",30)}Hz / 物理240Hz'
        draw.text((x,y+87), frequency,font=self.font,fill='white')
        self.encoder.stdin.write(np.asarray(mosaic).tobytes()); self.frame_rows.append(row); self.frame_times.append(before); self.frames += 1
        self.phase_label.text = phase+'  '+f'{self.steps/240:.2f}s'
        latest = self.latest_metrics if schedule else row['cameras']
        unseen = any(latest[id+'/RGB'].get('unseen',False) for id in ('CAM-06','CAM-07'))
        wrist_ok = all(latest[id+'/RGB']['two_fingers_visible'] for id in ('CAM-06','CAM-07'))
        self.visibility_label.text = '等待腕部采样' if unseen else '腕部最近采样：'+('双指均可见' if wrist_ok else '发现丢失帧')
        if abs(float(self.world.current_time)-before) > 1e-8:raise RuntimeError('捕图推进了物理时钟')
        after_q = np.asarray(self.art.get_joint_positions()).reshape(-1)
        if np.max(np.abs(after_q[self.controlled]-q[self.controlled])) > .00001:raise RuntimeError('捕图期间原生关节状态发生步进')
        self.write_progress('running')

    def write_progress(self, status):
        phase = self.plan[min(self.index,len(self.plan)-1)]['label']
        p = {'status': status, 'phase': phase, 'simulated_s': self.steps/240., 'planned_s': sum(x['steps'] for x in self.plan)/240.,
             'frames': self.frames, 'physics_steps': self.steps, 'wall_s': time.time()-self.started_at,
             'current_camera_check_hz': getattr(self,'check_hz',30), 'render_on_demand': bool(getattr(self,'render_on_demand',False)),
             'sampling_rates': getattr(self,'sampling_rates',None),
             'worst': self.worst}
        (self.out/'progress.json').write_text(json.dumps(p, ensure_ascii=False, indent=2))

    def finish(self, status, error=None):
        if not self.running:return
        self.running = False; self.world.pause(); self.ex.step = self.original_step
        for sensor in self.ex._shell_camera_sensors.values():sensor._hydra_texture.hydra_texture.set_updates_enabled(False)
        if status == 'stopped':
            q = np.asarray(self.art.get_joint_positions()).reshape(-1)
            self.art.set_joint_position_targets(q[self.controlled].reshape(1,-1), joint_indices=self.controlled)
        try:
            self.encoder.stdin.close(); self.encoder.wait(timeout=30); self.error_log.close()
        except Exception:pass
        if self.q:
            np.savez_compressed(self.out/'native_motion.npz', q=np.asarray(self.q), qd=np.asarray(self.qd),
                poses=np.asarray(self.poses), targets=np.asarray(self.commands), time=np.asarray(self.times),
                phase_id=np.asarray(self.phase_ids), rgb_time=np.asarray(self.frame_times))
        summary = {'status': status, 'error': error, 'physics_steps': self.steps, 'duration_s': self.steps/240.,
            'camera_frames': self.frames, 'camera_check_hz': getattr(self,'check_hz',30),
            'render_budget_change': getattr(self,'render_budget_change',None),
            'sampling_rates': getattr(self,'sampling_rates',None),
            'video_parts': getattr(self,'video_parts',None), 'wall_s': time.time()-self.started_at, 'worst': self.worst,
            'holds': self.holds, 'scope': '本次指定动作、固定基座空载；逐30Hz渲染帧检查，非全部姿态/支架碰撞验收'}
        if self.frame_rows:
            summary['cameras'] = {}
            for key in sorted({key for row in self.frame_rows for key in row['cameras']}):
                rows = [r['cameras'][key] for r in self.frame_rows if key in r['cameras']]
                camera = {'sampled_frames': len(rows),'max_obstruction_fraction': max(r['obstruction_fraction'] for r in rows),
                    'blocked_center_frames': sum(r['center_blocked'] for r in rows),
                    'obstruction_frames_over_1pct': sum(r['obstruction_fraction']>.01 for r in rows)}
                if 'two_fingers_visible' in rows[0]:
                    camera['all_frames_two_fingers_visible'] = all(r['two_fingers_visible'] for r in rows)
                    camera['lost_finger_frames'] = sum(not r['two_fingers_visible'] for r in rows)
                    camera['minimum_finger_pixels'] = min(x['pixels'] for r in rows for x in r['fingers'].values())
                    camera['minimum_pad_pixels'] = min(x['pad_pixels'] for r in rows for x in r['fingers'].values())
                if 'render_pose_position_error_m' in rows[0]:
                    camera['max_render_pose_position_error_m'] = max(r['render_pose_position_error_m'] for r in rows)
                    camera['max_render_pose_rotation_matrix_error'] = max(r['render_pose_rotation_matrix_error'] for r in rows)
                summary['cameras'][key] = camera
        (self.out/'frame_checks.json').write_text(json.dumps(self.frame_rows, ensure_ascii=False))
        (self.out/'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
        self.phase_label.text = '检查结束：'+status
        self.state_label.text = f'{self.steps/240:.2f}秒物理 / {self.frames}帧相机'
        self.ex._shell_motion_check_summary = summary; self.write_progress(status)


def install_and_start(executor, directory):
    import types
    assert executor.articulation is not None and not executor.world.is_playing()
    old = getattr(executor, '_shell_motion_check', None)
    assert old is None or not old.running, '已有检查正在运行'
    runner = CameraMotionCheck(executor, directory); executor._shell_motion_check = runner
    def step(self, render=None):
        if not runner.running:return runner.original_step(render=render)
        try:runner.tick()
        except Exception:
            runner.finish('failed', traceback.format_exc())
    executor.step = types.MethodType(step, executor)
    runner.start()
    return {'running': True, 'duration_s': sum(x['steps'] for x in runner.plan)/240.}
