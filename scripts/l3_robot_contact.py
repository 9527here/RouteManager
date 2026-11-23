#!/usr/bin/env python3
"""使用当前 RM65 人形真实指垫验证新按钮，弹簧目标保持不变。"""
import json
from pathlib import Path
from types import SimpleNamespace

from cabinet_contact import CabinetContact


class L3RobotContact(CabinetContact):
    def __init__(self, executor):
        self.executor = executor
        self.station = executor._l3_station
        self.output = self.station.output
        self.side = 'right'
        self.events = []
        original = executor._cabinet_probe
        root = '/World/L3Station/Controls/object_0_variant'
        self.probe = SimpleNamespace(stage=self.station.runtime.stage, iface=original.iface,
            controls={'Btn05': {'body0': root + '/Base', 'body1': root + '/Cap',
                               'joint': root + '/Joints/button_slide', 'kind': 'linear'}},
            _pose=original._pose, _write=self.write, capture=self.capture)

    def write(self, name, data):
        (self.output / name).write_text(json.dumps(data, indent=2) + '\n')

    def capture(self, name):
        from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
        capture_viewport_to_file(get_active_viewport(), str(self.output / name))

    def _guard(self):
        # 用户已明确暂缓旧裸机模型的自碰撞验证；新外壳URDF到位后可重新启用。
        if getattr(self.executor, '_defer_self_collision', False):
            return None
        guard = getattr(self.executor, '_collision_guard', None)
        return guard if guard is not None and guard.enabled else None

    def _contact_allowed(self, allowed):
        guard = self._guard()
        if guard is not None:
            guard.contact_allowed = allowed

    def plan_button(self, name='Btn05', approach_gap=.035):
        # 移动底盘漂移后，纯正对法兰路点可能超出臂展；仅在±20°内搜索接近方向。
        # 所有路点都先通过1mm/1°的IK检查，成功后才允许发手臂指令。
        guard = self._guard()
        base_q = guard.refresh() if guard is not None else None
        attempts = []
        for yaw in (0., -10., 10., -20., 20.):
            self._contact_step()
            try:
                plan = super().plan_button(name, approach_gap, approach_yaw_deg=yaw,
                    candidate_validator=(lambda arm: guard.arm_clear(arm, base_q)) if guard is not None else None)
            except RuntimeError as error:
                if not str(error).startswith('gap='):
                    raise
                attempts.append({'yaw_deg': yaw, 'error': str(error)})
                continue
            plan['approach_attempts'] = attempts
            return plan
        self.write('plugin_approach_failure.json', attempts)
        raise RuntimeError('当前站位超出手臂可达范围，请调整机器人与按钮的相对位置')

    def _contact_step(self):
        self.executor.step(render=True)
        if getattr(self.station, '_robot_cancel', False):
            raise InterruptedError('用户停止人形动作')

    def _motion_profile(self):
        """演示速度与模型上限分开记录，不能把参考速度误当成实物额定值。"""
        if hasattr(self, '_speed_profile'):
            return self._speed_profile
        import numpy as np
        import xml.etree.ElementTree as ET
        path = Path(__file__).resolve().parents[1] / 'assets/l3_operable/mobile_operation_profile.json'
        profile = json.loads(path.read_text()) if path.is_file() else {}
        reference = float(profile.get('arm_max_joint_speed_rad_s', .5))
        tcp_speed = float(profile.get('press_tcp_speed_m_s', .02))
        if not np.isfinite([reference, tcp_speed]).all() or min(reference, tcp_speed) <= 0.:
            raise ValueError('人形参考运动速度必须为有限正数')
        names = [f'right_arm_{i}_joint' for i in range(1, 7)]
        source = self.executor._config['robot']['presets']['v3_ctag2f120_rm65']['urdf_path']
        joints = {joint.get('name'): joint for joint in ET.parse(source).getroot().findall('joint')}
        try:
            urdf_limits = np.array([float(joints[name].find('limit').get('velocity')) for name in names])
        except (KeyError, AttributeError, TypeError, ValueError) as error:
            raise RuntimeError('当前右臂URDF缺少有效速度上限，不能生成提速轨迹') from error
        robot = self.executor.articulation
        if hasattr(robot, 'get_joint_max_velocities'):
            physics_limits = np.asarray(robot.get_joint_max_velocities(joint_names=names), dtype=float).reshape(-1)
        else:
            values = np.asarray(robot._physics_view.get_dof_max_velocities(), dtype=float).reshape(-1)
            physics_limits = values[[robot.dof_names.index(name) for name in names]]
        if (urdf_limits.shape != (6,) or physics_limits.shape != (6,)
                or not np.isfinite(urdf_limits).all() or not np.isfinite(physics_limits).all()
                or np.any(urdf_limits <= 0.) or np.any(physics_limits <= 0.)):
            raise RuntimeError('当前右臂模型或物理速度上限异常，不能生成提速轨迹')
        effective = np.minimum(np.minimum(urdf_limits, physics_limits), reference)
        self._speed_profile = {'status': '仿真参考速度，待实测', 'calibrated_to_user_hardware': False,
            'arm_max_joint_speed_rad_s': reference, 'press_tcp_speed_m_s': tcp_speed,
            'urdf_joint_velocity_limits_rad_s': urdf_limits.tolist(),
            'physics_joint_velocity_limits_rad_s': physics_limits.tolist(),
            'effective_joint_speed_limits_rad_s': effective.tolist(),
            'settle_position_tolerance_rad': .005, 'settle_velocity_tolerance_rad_s': .05,
            'settle_stable_time_s': .1, 'tracking_gate_rad': .02,
            'tracking_catchup_timeout_s': 8., 'arm_reference_acceleration_rad_s2': .6,
            'trajectory_profile': 'quintic_smooth_feedback_clock_with_velocity_feedforward',
            'urdf_source': source}
        return self._speed_profile

    def _segment_frames(self, start, goal, dt, *, tcp_distance_m=None):
        import numpy as np
        if not np.isfinite(dt) or dt <= 0.:
            raise RuntimeError('仿真渲染步长异常')
        profile = self._motion_profile()
        limits = np.asarray(profile['effective_joint_speed_limits_rad_s'])
        duration = float(np.max(1.875 * abs(np.asarray(goal)-np.asarray(start)) / limits))
        acceleration = profile.get('arm_reference_acceleration_rad_s2', .6)
        duration = max(duration, float(np.sqrt(5.774*np.max(abs(np.asarray(goal)-np.asarray(start)))/acceleration)))
        minimum = 2
        if tcp_distance_m is not None:
            duration = max(duration, 1.875 * abs(float(tcp_distance_m)) / profile['press_tcp_speed_m_s'])
            minimum = 12
        return max(minimum, int(np.ceil(duration/dt)))

    def _arm_feedback(self):
        import numpy as np
        robot = self.executor.articulation
        names = [f'right_arm_{i}_joint' for i in range(1, 7)]
        indices = [robot.dof_names.index(name) for name in names]
        position = np.asarray(robot.get_joint_positions()).reshape(-1)[indices]
        try:
            velocity = np.asarray(robot.get_joint_velocities()).reshape(-1)[indices]
        except (AttributeError, IndexError, TypeError, RuntimeError):
            velocity = None
        if not np.isfinite(position).all() or (velocity is not None and not np.isfinite(velocity).all()):
            self.station.stop()
            raise RuntimeError('手臂位置或速度反馈异常，已停止后续动作')
        return position, velocity

    def _hold_arm(self):
        names = [f'right_arm_{i}_joint' for i in range(1, 7)]
        actual, _ = self._arm_feedback()
        self.executor.send_joint_command(actual.tolist(), duration=0, joint_names=names)

    def _wait_arm_settled(self, target, max_frames):
        """用真实位置窗口验证停稳，原生速度只保留诊断，不能因偏置永久等待。"""
        import numpy as np
        profile = self._motion_profile()
        dt = float(self.executor.world.get_rendering_dt())
        target = np.asarray(target)
        window = max(2, int(np.ceil(profile['settle_stable_time_s']/dt)))
        positions = []
        actual, velocity = self._arm_feedback()
        settled = False
        speed = float('inf')
        for count in range(1, max(1, int(max_frames)) + 1):
            self._contact_step()
            actual, velocity = self._arm_feedback()
            positions.append(actual.copy())
            positions = positions[-(window+1):]
            error = float(np.max(abs(actual-target)))
            if len(positions) == window+1:
                speed = float(np.max(np.ptp(positions, axis=0))/(window*dt))
                settled = (error <= profile['settle_position_tolerance_rad']
                           and speed <= profile['settle_velocity_tolerance_rad_s'])
                if settled:
                    break
        error = float(np.max(abs(actual-target)))
        self._last_settle = {'frames': count, 'max_frames': int(max_frames),
            'stable_time_s': window*dt if settled else 0., 'settled': bool(settled),
            'position_error_rad': error, 'position_window_speed_rad_s': speed,
            'native_velocity_rad_s': None if velocity is None else velocity.tolist(),
            'velocity_source': '真实关节位置窗口'}
        if not settled:
            self._hold_arm()
            index = int(np.argmax(abs(actual-target)))+1
            raise RuntimeError(f'右臂第{index}轴未停稳，最大位置误差{np.rad2deg(error):.2f}°，已保持实测姿态')
        return error

    def _set_arm_velocity(self, velocity):
        import numpy as np
        robot = self.executor.articulation
        indices = [robot.dof_names.index(f'right_arm_{i}_joint') for i in range(1, 7)]
        # 只写右臂六轴驱动目标；绝不能用高层set_joint_velocities污染其他关节。
        robot.set_joint_velocity_targets(np.asarray(velocity, dtype=np.float32).reshape(1, 6),
                                         joint_indices=indices)

    def _follow_arm_segment(self, start, goal, count, *, on_step=None):
        """五次轨迹与连续调速时钟，避免反馈门限两侧反复急停/起步。"""
        import numpy as np
        names = [f'right_arm_{i}_joint' for i in range(1, 7)]
        dt = float(self.executor.world.get_rendering_dt())
        start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
        command = start.copy()
        profile = self._motion_profile()
        gate = float(profile.get('tracking_gate_rad', .02))
        timeout = float(profile.get('tracking_catchup_timeout_s', 8.))
        progress = delayed_s = 0.
        scale = 1.
        max_error = 0.
        executed = 0
        self._set_arm_velocity(np.zeros(6))
        try:
            while progress < count:
                if getattr(self.station, '_robot_cancel', False):
                    raise InterruptedError('用户停止人形动作')
                actual, _ = self._arm_feedback()
                error = float(np.max(abs(actual-command)))
                max_error = max(max_error, error)
                desired_scale = float(np.clip((gate-error)/(.75*gate), 0., 1.))
                scale += (desired_scale-scale)*dt/(.08+dt)
                if error > 2*gate:
                    scale = 0.
                delayed_s += (1-scale)*dt
                if delayed_s > timeout:
                    self._hold_arm()
                    raise RuntimeError(f'右臂跟踪受阻超过{timeout:g}秒，已保持实测姿态')
                advance = min(scale, count-progress)
                progress += advance
                u = progress/count
                blend = u**3*(10-15*u+6*u*u)
                command = start+(goal-start)*blend
                velocity = (goal-start)*30*u*u*(1-u)**2*advance/(count*dt)
                self.executor.send_joint_command(command.tolist(), duration=0, joint_names=names)
                self._set_arm_velocity(velocity)
                self._contact_step()
                executed += 1
                if on_step is not None and on_step():
                    break
        finally:
            self._set_arm_velocity(np.zeros(6))
        self._last_tracking = {'planned_frames': int(count), 'progress_frames': float(progress),
            'executed_frames': executed, 'feedback_wait_frames': delayed_s/dt,
            'tracking_gate_rad': gate, 'max_tracking_error_rad': max_error,
            'catchup_timeout_s': timeout, 'trajectory_profile': 'quintic_smooth_clock_velocity_feedforward'}
        return command

    def _move_arm(self, target, frames=180, settle=120):
        import numpy as np
        guard = self._guard()
        if guard is not None:
            path = guard.plan(target)
            self.motion_paths.append(dict(guard.last_path))
        else:
            start, _ = self._arm_feedback()
            goal = np.asarray(target, dtype=float)
            if goal.shape != start.shape or not np.isfinite(goal).all():
                raise ValueError('手臂目标维度或数值异常')
            path = [start, goal]
            self.motion_paths.append({'collision_check_enabled': False,
                'method': 'feedback_governed_joint_interpolation', 'start': start.tolist(), 'goal': goal.tolist()})
        dt = float(self.executor.world.get_rendering_dt())
        if not hasattr(self, 'motion_timing'):
            self.motion_timing = []
        for start, goal in zip(path, path[1:]):
            count = self._segment_frames(start, goal, dt)
            self._follow_arm_segment(start, goal, count)
            self.motion_timing.append({'kind': 'arm_interpolation', 'frames': count,
                'legacy_reference_frames': int(frames), 'rendering_dt_s': dt,
                'command_peak_joint_speed_rad_s': (1.875*abs(goal-start)/(count*dt)).tolist(),
                **self._last_tracking})
        error = self._wait_arm_settled(target, settle)
        self.motion_timing.append({'kind': 'arm_feedback_settle', **self._last_settle})
        return error

    def _retarget_button_waypoint(self, plan, waypoint, cycle):
        """保持未按下按钮的世界基准，只按当前机身/底盘反馈重算法兰关节目标。"""
        import numpy as np
        from scipy.spatial.transform import Rotation
        import arm_kin
        chain, seed, A, base, limits, names = self._kinematics()
        if list(names) != list(plan['joint_names']):
            raise RuntimeError('按压规划与当前手臂关节顺序不一致')
        surface = np.asarray(plan['surface'], dtype=float)
        R = np.asarray(plan['R'], dtype=float)
        tip = np.asarray(plan['tip_local'], dtype=float)
        gap = float(waypoint['gap'])
        # 不能读取正在被压动的Cap作为新基准，否则目标会随按钮退让而继续向内追赶。
        target_tcp = surface - np.array([gap, 0., 0.])
        target_flange = target_tcp - R @ tip
        row = {'cycle': int(cycle), 'gap_m': gap, 'surface_reference_frozen': True,
               'unpressed_surface_world': surface.tolist(), 'target_tcp_world': target_tcp.tolist(),
               'target_flange_world': target_flange.tolist(), 'arm_base_world': np.asarray(base).tolist(),
               'arm_base_rotation_world': np.asarray(A).tolist(), 'seed_actual_q': np.asarray(seed).tolist()}
        if not hasattr(self, 'retarget_history'):
            self.retarget_history = []
        try:
            goal = self._solve_pose(chain, A, base, limits, target_flange, R, seed)
            position, rotation = arm_kin.ee_world(chain, goal, A, base)
            position_error = float(np.linalg.norm(position-target_flange))
            orientation_error = float(Rotation.from_matrix(R @ rotation.T).magnitude())
            if (not np.isfinite(goal).all() or position_error > .001
                    or orientation_error > np.deg2rad(1.)):
                raise RuntimeError('按钮路点重规划未通过1毫米/1度门限')
        except RuntimeError as error:
            row.update(pass_ik=False, error=str(error))
            self.retarget_history.append(row)
            self.write('robot_button_retarget.json', self.retarget_history)
            raise RuntimeError('按压路点重规划失败：' + str(error).replace('旋钮', '按钮')) from error
        row.update(pass_ik=True, goal_q=np.asarray(goal).tolist(), position_error_mm=position_error*1000.,
                   orientation_error_deg=float(np.rad2deg(orientation_error)),
                   max_joint_change_rad=float(np.max(abs(np.asarray(goal)-np.asarray(seed)))))
        self.retarget_history.append(row)
        self.write('robot_button_retarget.json', self.retarget_history)
        return np.asarray(goal)

    def button(self, cycles=3):
        import numpy as np
        from pxr import UsdPhysics
        if self.station.queue:
            raise RuntimeError('请先停止机构测试负载，不能和人形接触同时加载')
        guard = self._guard()
        self.motion_paths = []
        self.motion_timing = []
        self.retarget_history = []
        speed_profile = self._motion_profile()
        if guard is not None:
            guard.contact_allowed = False
            guard.events = []
            if guard.violations(guard.refresh()):
                raise RuntimeError('起始姿态碰撞或净空不足，已禁止人形动作')
        runtime = self.station.runtime
        view = runtime.devices['object_0_variant']
        drive = UsdPhysics.DriveAPI(self.probe.stage.GetPrimAtPath(self.probe.controls['Btn05']['joint']), 'linear')
        original_target = float(drive.GetTargetPositionAttr().Get())
        original_state = self._state()
        arm_names = [f'right_arm_{i}_joint' for i in range(1, 7)]
        saved_q = [original_state['positions'][original_state['joint_names'].index(n)] for n in arm_names]
        self.executor.set_gripper_position(side='right', position=7)
        for _ in range(120):
            self._contact_step()
        result = {'method': 'RM65 actual finger pad contact; no button actuation command',
                  'preload_drive_target_m': original_target, 'cycles': [], 'pass': False,
                  'motion_speed_reference': speed_profile,
                  'collision_check_enabled': guard is not None,
                  'collision_validation': 'enabled' if guard is not None else 'deferred_pending_shell_urdf'}
        self._listen('Btn05')
        try:
            for cycle in range(cycles):
                self.station._status = '人形动作：正在规划接近姿态'
                # 移动底盘在接触反力下会有毫米级位移，每次用最新基座/指垫重规划。
                self._contact_allowed(True)
                plan = self.plan_button('Btn05', approach_gap=.035)
                self._contact_allowed(False)
                self.write('new_button_plan.json', plan)
                self.write(f'robot_button_plan_{cycle + 1}.json', plan)
                self.contact_total = 0
                self.max_contact_impulse = 0.
                row = {'cycle': cycle + 1, 'samples': [],
                       'indicator_before': bool(runtime.states['object_0_variant']['indicator_on']),
                       'indicator_transitions_before': int(runtime.states['object_0_variant'].get('indicator_transitions', 0))}
                self.station._status = '人形动作：正在接近绿色按钮'
                self._move_arm(plan['waypoints'][0]['q'], frames=180, settle=90)
                self.station._status = '人形动作：正在按压按钮'
                self._contact_allowed(True)
                previous_gap = float(plan['waypoints'][0]['gap'])
                for waypoint in plan['waypoints'][1:]:
                    # 触发到位立即退出，避免用手臂伺服继续挤压4.3mm硬止挡。
                    if waypoint['gap'] < -.004:
                        break
                    goal = self._retarget_button_waypoint(plan, waypoint, cycle + 1)
                    start, _ = self._arm_feedback()
                    if guard is not None:
                        if len(guard.plan(goal)) != 2:
                            raise RuntimeError('按压直线路径受阻，已停止')
                        self.motion_paths.append(dict(guard.last_path))
                    dt = float(self.executor.world.get_rendering_dt())
                    count = self._segment_frames(start, goal, dt,
                        tcp_distance_m=abs(float(waypoint['gap'])-previous_gap))
                    def reached_button():
                        runtime.step(0.)
                        feedback = runtime.states['object_0_variant']
                        return feedback['pressed'] and feedback['stroke_m'] >= .0029
                    command = self._follow_arm_segment(start, goal, count, on_step=reached_button)
                    self.motion_timing.append({'kind': 'button_contact_approach', 'planned_frames': count,
                        'executed_frames': self._last_tracking['progress_frames']+self._last_tracking['feedback_wait_frames'],
                        'tracking': self._last_tracking, 'from_gap_m': previous_gap, 'to_gap_m': float(waypoint['gap']),
                        'rendering_dt_s': dt,
                        'command_peak_joint_speed_rad_s': (1.875*abs(goal-start)/(count*dt)).tolist()})
                    previous_gap = float(waypoint['gap'])
                    self._wait_arm_settled(command, 30)
                    self.motion_timing.append({'kind': 'button_feedback_settle', **self._last_settle})
                    runtime.step(0.)
                    sample = dict(runtime.states['object_0_variant'])
                    row['samples'].append(sample)
                    if sample['stroke_m'] >= .0028 and sample['pressed']:
                        break
                row['pressed'] = dict(runtime.states['object_0_variant'])
                self.capture(f'robot_button_pressed_{cycle + 1}.png')
                self.station._status = '人形动作：正在松开并回撤'
                self._move_arm(plan['waypoints'][0]['q'], frames=180, settle=180)
                self._contact_allowed(False)
                runtime.step(0.)
                row['released'] = dict(runtime.states['object_0_variant'])
                row['max_contact_impulse_Ns'] = self.max_contact_impulse
                row['contact_events'] = self.contact_total
                row['pass'] = bool(row['pressed']['pressed']
                                   and row['pressed']['indicator_on'] != row['indicator_before']
                                   and row['released']['indicator_on'] == row['pressed']['indicator_on']
                                   and row['released'].get('indicator_transitions', 0) == row['indicator_transitions_before']+1
                                   and not row['released']['pressed'] and row['released']['stroke_m'] < .0002
                                   and self.max_contact_impulse > 1e-8
                                   and abs(float(drive.GetTargetPositionAttr().Get()) - original_target) < 1e-8)
                result['cycles'].append(row)
                self.write('robot_button_contact.json', result)
                if not row['pass']:
                    break
            result['pass'] = all(r['pass'] for r in result['cycles']) and len(result['cycles']) == cycles
        except Exception as error:
            result['error'] = type(error).__name__ + ': ' + str(error)
            raise
        finally:
            self.subscription = None
            if getattr(self.station, '_robot_cancel', False) or result.get('error'):
                # 停止或跟踪失败时保持实测手臂姿态，不自动执行尚未确认的回程。
                state = self._state()
                hold = [state['positions'][state['joint_names'].index(n)] for n in arm_names]
                self.executor.send_joint_command(hold, duration=0, joint_names=arm_names)
                result['cancelled'] = bool(getattr(self.station, '_robot_cancel', False))
            else:
                self.station._status = '人形动作：正在恢复手臂姿态'
                try:
                    self._move_arm(saved_q, frames=180, settle=180)
                except Exception as error:
                    result['pass'] = False
                    result['error'] = '手臂恢复未完成：' + str(error)
                    self._hold_arm()
            self._contact_allowed(False)
            result['collision_events'] = list(guard.events) if guard is not None else []
            result['motion_paths'] = self.motion_paths
            result['motion_timing'] = self.motion_timing
            result['button_retarget_history'] = self.retarget_history
            result['collision_checked_paths'] = self.motion_paths if guard is not None else []
            result['contact_samples'] = self.events
            result['final_drive_target_m'] = float(drive.GetTargetPositionAttr().Get())
            result['robot_finite'] = bool(np.isfinite(self.executor.articulation.get_joint_positions()).all())
            self.write('robot_button_contact.json', result)
            self.capture('robot_button_released.png')
        if result.get('error'):
            raise RuntimeError(result['error'])
        return result
