"""动力柜旋钮的连续关节轨迹；不驱动旋钮本身。"""
import math
import numpy as np
from scipy.interpolate import PchipInterpolator


def solve_knob_pose(chain, arm_rotation, arm_base, limits, target, orientation, seed, elbow_sign):
    """沿抓取时的肘部IK分支求解，避免经过奇异位形时随机换分支。"""
    import arm_kin
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    limits = np.asarray(limits, dtype=float)
    seed = np.asarray(seed, dtype=float)
    if (limits.shape != (6, 2) or seed.shape != (6,) or not np.isfinite(limits).all()
            or not np.isfinite(seed).all() or elbow_sign not in (-1, 1)):
        raise ValueError('旋钮IK的关节限位、初值或肘部分支无效')
    lower, upper = limits[:, 0].copy()+.02, limits[:, 1].copy()-.02
    if elbow_sign > 0:
        lower[2] = max(lower[2], 0.)
    else:
        upper[2] = min(upper[2], 0.)
    if np.any(lower >= upper):
        raise RuntimeError('旋钮肘部分支不在实际关节限位内')
    seed = np.minimum(np.maximum(seed, lower+1e-8), upper-1e-8)
    def error(q):
        position, rotation = arm_kin.ee_world(chain, q, arm_rotation, arm_base)
        return np.r_[position-target, .25*Rotation.from_matrix(orientation@rotation.T).as_rotvec()]
    def valid(fit):
        residual = error(fit.x)
        return (np.isfinite(fit.x).all() and np.isfinite(residual).all()
                and np.linalg.norm(residual[:3]) <= .001
                and np.linalg.norm(residual[3:]) <= .25*np.deg2rad(1.))
    fit = least_squares(error, seed, bounds=(lower, upper), max_nfev=250)
    if valid(fit):
        return fit.x
    # 奇异点附近初值可能收敛到分支边界；只在同一肘部分支内作确定性重试。
    candidates = []
    for offset in (-.01, .01, -.05, .05, -.15, .15):
        candidate = seed.copy()
        candidate[2] = np.clip(seed[2] + elbow_sign*offset, lower[2]+1e-8, upper[2]-1e-8)
        fit = least_squares(error, candidate, bounds=(lower, upper), max_nfev=250)
        if valid(fit):
            candidates.append(fit.x)
    if not candidates:
        raise RuntimeError('旋钮当前肘部分支无法满足1毫米/1度IK要求，已停止')
    return min(candidates, key=lambda q: float(np.max(np.abs(q-seed))))


def split_turn_segments(waypoints):
    """只在目标换向点停下，保留用于解算圆弧的中间路点。"""
    result, segment = [], []
    for waypoint in waypoints:
        segment.append(waypoint)
        if waypoint['angle'] in (30, 0, -30):
            result.append(segment)
            segment = []
    if segment or not result:
        raise ValueError('旋钮轨迹缺少完整换向点')
    return result


class JointArc:
    """逐关节保形插值，整段五次时间律；中间IK路点不再减速至零。"""
    def __init__(self, start, waypoints, start_angle, dt, speed_limits, acceleration):
        points = np.asarray([start] + [row['q'] for row in waypoints], dtype=float)
        angles = np.asarray([start_angle] + [row['angle'] for row in waypoints], dtype=float)
        limits = np.asarray(speed_limits, dtype=float)
        if (points.ndim != 2 or points.shape[1] != 6 or points.shape[0] < 2
                or limits.shape != (6,) or not np.isfinite(points).all()
                or not np.isfinite(angles).all() or not np.isfinite(limits).all()
                or np.any(limits <= 0.) or not math.isfinite(dt) or dt <= 0.
                or not math.isfinite(acceleration) or acceleration <= 0.):
            raise ValueError('旋钮轨迹、速度或步长无效')
        if np.max(np.abs(np.diff(points, axis=0))) > .3:
            raise RuntimeError('旋钮圆弧IK分支跳变，禁止执行')
        direction = np.sign(angles[-1] - angles[0])
        if direction == 0. or np.any(direction * np.diff(angles) <= 0.):
            raise ValueError('旋钮单段角度必须严格朝目标变化')
        self.dt = float(dt)
        self.speed_limits = limits
        self.knots = np.linspace(0., 1., len(points))
        self.curve = PchipInterpolator(self.knots, points, axis=0)
        self.angles = angles
        # 在整段上估计速度/加速度极值；冗余采样与余量用于覆盖分段导数变化。
        u = np.linspace(0., 1., max(257, 128 * (len(points) - 1) + 1))
        s = u**3 * (10. - 15.*u + 6.*u*u)
        ds = 30.*u*u*(1.-u)**2
        dds = 60.*u*(1.-u)*(1.-2.*u)
        dq = self.curve.derivative()(s) * ds[:, None]
        ddq = self.curve.derivative(2)(s) * ds[:, None]**2 + self.curve.derivative()(s) * dds[:, None]
        duration = max(.5, float(np.max(np.abs(dq) / limits)),
                       float(np.sqrt(np.max(np.abs(ddq)) / acceleration))) * 1.05
        self.frames = max(2, int(math.ceil(duration / self.dt)))

    def sample(self, progress):
        u = float(np.clip(progress / self.frames, 0., 1.))
        s = u**3 * (10. - 15.*u + 6.*u*u)
        q = np.asarray(self.curve(s), dtype=float)
        angle = float(np.interp(s, self.knots, self.angles))
        return q, angle


def grip_reference_step(command, contacts, physics_dt, control_dt, both_loaded):
    """沿用初次夹持的1N参考和0.5mm压入预算，转动时补偿载荷下降。"""
    if not math.isfinite(command) or not 1.<=command<=1000.:
        raise RuntimeError('夹爪位置反馈无效')
    if not math.isfinite(physics_dt) or physics_dt<=0. or not math.isfinite(control_dt) or control_dt<=0.:
        raise RuntimeError('夹持反馈的仿真步长无效')
    forces=[float(contacts[side+'_pad_normal_impulse_Ns'])/physics_dt for side in ('left','right')]
    if not np.isfinite(forces).all() or min(forces)<0.:
        raise RuntimeError('夹持载荷反馈无效')
    if not both_loaded and max(forces)>20.:
        raise RuntimeError('旋钮单侧夹持载荷超过20N仿真参考，已停止')
    depths=[]
    for event in contacts.get('events',[]):
        for sample in event.get('samples',[]):
            if sample.get('normal_impulse_magnitude_Ns',0.)>0.:
                depths.append(max(0.,-float(sample['separation_m'])))
    penetration=sum(sorted(depths,reverse=True)[:2])
    if not math.isfinite(penetration) or penetration>.0005:
        raise RuntimeError('旋钮接触压入量超过0.5毫米参考预算，已停止')
    target=max(1.,float(command)-60.*control_dt) if min(forces)<1. else float(command)
    return target,forces,penetration


def follow_arc(contact, waypoints, initial_rotation, body_path, report_configuration):
    """按真实臂反馈调节整段轨迹时钟，并持续检查下把手双侧承载和实际角度。"""
    from scipy.spatial.transform import Rotation
    from l3_contact_grasp import require_lower_handle_contacts
    from valve_feedback import _contacts
    from valve_runtime import _load_bearing_pads

    dt = float(contact.executor.world.get_rendering_dt())
    profile = contact._motion_profile()
    limits = np.asarray(profile['effective_joint_speed_limits_rad_s'], dtype=float)
    gate = float(profile.get('tracking_gate_rad', .02))
    timeout = float(profile.get('tracking_catchup_timeout_s', 8.))
    acceleration = float(profile.get('arm_reference_acceleration_rad_s2', .6))
    names = [f'right_arm_{i}_joint' for i in range(1, 7)]

    def actual_angle():
        _, quaternion = contact.probe._pose(body_path)
        rotation = Rotation.from_quat([quaternion.GetReal(), *quaternion.GetImaginary()], scalar_first=True)
        value = float((rotation * initial_rotation.inv()).as_rotvec()[0] * 180. / np.pi)
        if not math.isfinite(value):
            raise RuntimeError('旋钮角度反馈无效，已停止')
        return value

    start, _ = contact._arm_feedback()
    start_angle = actual_angle()
    arc = JointArc(start, waypoints, start_angle, dt, limits, acceleration)
    goal = float(waypoints[-1]['angle'])
    direction = np.sign(goal - start_angle)
    progress = delayed = lost = 0.
    scale = 1.
    command = start.copy()
    previous_time = float(contact.executor.world.current_time)
    records = []
    max_error = 0.
    initial_relative_tcp = None
    grip_target = (float(contact._state()['sides']['right']['gripper']['position'])
                   if hasattr(contact,'pad_sources') else None)
    contact._set_arm_velocity(np.zeros(6))
    try:
        while progress < arc.frames:
            if contact._robot_cancel or (contact.output / 'STOP').exists():
                contact._robot_cancel = True
                raise InterruptedError('用户停止动力柜旋钮动作')
            actual_q, _ = contact._arm_feedback()
            error = float(np.max(np.abs(actual_q - command)))
            max_error = max(max_error, error)
            desired_scale = float(np.clip((gate-error)/(.75*gate), 0., 1.))
            scale += (desired_scale-scale)*dt/(.08+dt)
            if error > 2.*gate:
                scale = 0.
            delayed += (1.-scale)*dt
            if delayed > timeout:
                raise RuntimeError('旋钮转动时手臂跟踪受阻，已停止')
            advance = min(scale, arc.frames-progress)
            progress += advance
            target, desired_angle = arc.sample(progress)
            velocity = (target-command)/dt
            if not np.isfinite(velocity).all() or np.any(np.abs(velocity) > limits * 1.001):
                raise RuntimeError('旋钮转动目标超出右臂参考速度，已停止')
            contact.executor.send_joint_command(target.tolist(), duration=0., joint_names=names)
            contact._set_arm_velocity(velocity)
            contact._contact_step()
            current_time = float(contact.executor.world.current_time)
            if not math.isfinite(current_time) or current_time <= previous_time:
                raise RuntimeError('物理仿真未推进，旋钮动作已停止')
            previous_time = current_time
            command = target
            contacts = _contacts(contact.probe.stage, body_path, contact.executor.robot_prim_path, report_configuration)
            both = all(_load_bearing_pads(contacts))
            require_lower_handle_contacts(contacts)
            forces=penetration=None
            if grip_target is not None:
                target_grip,forces,penetration=grip_reference_step(grip_target,contacts,
                    float(contact.executor.world.get_physics_dt()),dt,both)
                if target_grip < grip_target:
                    contact.executor.set_gripper_position(side='right',position=target_grip)
                    grip_target=target_grip
            lost = 0. if both else lost + dt
            if lost > .15:
                raise RuntimeError('旋钮转动中双指垫失载，已停止')
            angle = actual_angle()
            if direction * (angle-start_angle) < -2.:
                raise RuntimeError('旋钮实际转动方向相反，已停止')
            if abs(desired_angle-angle) > 8.:
                raise RuntimeError('旋钮实际角度未跟随轨迹，已停止')
            actual_q, _ = contact._arm_feedback()
            row={'sim_time': current_time, 'target_deg': desired_angle, 'actual_deg': angle,
                'q_command': command.tolist(), 'q_actual': actual_q.tolist(),
                'velocity_command_rad_s': velocity.tolist(), 'both_loaded': both,
                'left_pad_impulse_Ns': contacts['left_pad_normal_impulse_Ns'],
                'right_pad_impulse_Ns': contacts['right_pad_normal_impulse_Ns']}
            if grip_target is not None:
                row.update(gripper_position_target=grip_target,pad_force_reference_N=forces,
                           contact_penetration_budget_m=penetration)
            if hasattr(contact,'pad_sources'):
                from l3_manipulation import L3Manipulation
                tcp,_,_,_,_=L3Manipulation.pad_measure(contact)
                position,quaternion=contact.probe._pose(body_path)
                wheel=Rotation.from_quat([quaternion.GetReal(),*quaternion.GetImaginary()],scalar_first=True)
                relative=wheel.inv().apply(np.asarray(tcp)-np.asarray(position))
                if not np.isfinite(relative).all():raise RuntimeError('旋钮夹持TCP反馈无效')
                if initial_relative_tcp is None:initial_relative_tcp=relative.copy()
                row['tcp_in_handle_m']=relative.tolist()
                row['tcp_relative_drift_mm']=float(np.linalg.norm(relative-initial_relative_tcp)*1000.)
            records.append(row)
    finally:
        if not getattr(contact.executor,'_physics_view_fault',None):
            contact._set_arm_velocity(np.zeros(6))
        contact.knob_trace.extend(records)
        contact.write('knob_trajectory_feedback.json', contact.knob_trace)
    actual_q, _ = contact._arm_feedback()
    return {'target': goal, 'actual': actual_angle(), 'arm_error_rad': float(np.max(np.abs(actual_q-command))),
            'planned_frames': arc.frames, 'executed_frames': len(records), 'feedback_wait_s': delayed,
            'max_tracking_error_rad': max_error, 'profile': 'whole_arc_pchip_quintic_feedback'}
