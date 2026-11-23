"""纯数值手柄相对位姿与连续 IK；模型/参考点由运行时实测提供。"""
import numpy as np
import time
from scipy.spatial.transform import Rotation
import arm_kin

# OpenXR +X右/+Y上/-Z前 → 机器人 +X前/+Y左/+Z上；与项目既有实测一致。
XR_TO_ROBOT = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])


def pose(p):
    p = np.asarray(p, dtype=float)
    return p[:3], Rotation.from_quat(p[3:]).as_matrix()


def align(head_pose, robot_rotation):
    _, head_rotation = pose(head_pose)
    forward = XR_TO_ROBOT @ head_rotation @ np.array([0., 0., -1.])
    if np.linalg.norm(forward[:2]) < .2:
        raise ValueError('请平视前方后对齐朝向')
    yaw = np.arctan2(robot_rotation[1, 0], robot_rotation[0, 0]) - np.arctan2(forward[1], forward[0])
    return Rotation.from_rotvec([0., 0., yaw]).as_matrix() @ XR_TO_ROBOT


class Clutch:
    def __init__(self, settle_s=0., clock=time.monotonic):
        self.settle_s, self.clock = settle_s, clock
        self.reset()

    def reset(self):
        self.released = False
        self.anchor = None
        self.last_pose = None

    def update(self, controller, position, rotation, opening, mapping, scale):
        if not controller['valid']:
            self.reset()
            return None
        if controller['grip'] <= .5:
            self.released, self.anchor = True, None
            self.last_pose = None
            return None
        if not self.released or controller['grip'] < .75:
            return None
        p, r = pose(controller['pose'])
        if self.last_pose is not None:
            previous_p, previous_r = self.last_pose
            if (np.linalg.norm(p-previous_p) > .08 or
                    np.linalg.norm(Rotation.from_matrix(r @ previous_r.T).as_rotvec()) > .6):
                self.reset()
                raise ValueError('手柄位姿跳变，可能发生重定位；请松开侧握后重新接管')
        self.last_pose = (p.copy(), r.copy())
        if self.anchor is None:
            self.anchor = (p.copy(), r.copy(), position.copy(), rotation.copy(), opening, controller['trigger'])
            self.engaged_at = self.clock()
        if self.clock()-self.engaged_at < self.settle_s:
            # 捏侧握会带动手柄；接合短窗口持续重锚，吸收这一段非意图位移。
            self.anchor = (p.copy(), r.copy(), position.copy(), rotation.copy(), opening, controller['trigger'])
        p0, r0, x0, R0, g0, trigger0 = self.anchor
        delta = mapping @ (p-p0) * scale
        if np.linalg.norm(delta) > .35:
            self.reset()
            raise ValueError('手柄超出本次离合工作区，请松开后重新接管')
        return (x0+delta, mapping @ r @ r0.T @ mapping.T @ R0,
                float(np.clip(g0+trigger0-controller['trigger'], 0., 1.)))


def step_ik(chain, q, limits, R_ab, t_ab, offset, target, dt, speed=.8, rotation=True):
    """只从实际 q 迈出一个有界目标；不跨分支寻找远处解。"""
    q = np.asarray(q, float)
    R, t = arm_kin.fk(chain, q)
    Rw = R_ab @ R
    position = R_ab @ t + t_ab + Rw @ offset
    error = np.r_[target[0]-position, Rotation.from_matrix(target[1] @ Rw.T).as_rotvec() if rotation else np.zeros(3)]
    if np.linalg.norm(error[:3]) < .0008:
        error[:3] = 0.
    if np.linalg.norm(error[3:]) < .008:
        error[3:] = 0.
    # 控制点偏移的角速度叉乘项，不能把连杆质心雅可比当 TCP 雅可比。
    J = arm_kin.jacobian(chain, q, R_ab, t_ab)
    J[:, :3] += np.cross(J[:, 3:], Rw @ offset)
    J = J.T
    if not rotation:
        J[3:] = 0.
    error[:3] *= min(1., .15*dt/max(np.linalg.norm(error[:3]), 1e-12))
    error[3:] *= min(1., .8*dt/max(np.linalg.norm(error[3:]), 1e-12))
    weights = np.diag([1., 1., 1., .3, .3, .3])
    A, b = weights @ J, weights @ error
    dq = A.T @ np.linalg.solve(A @ A.T + .025**2*np.eye(6), b)
    dq = np.clip(dq, -np.asarray(speed)*dt, np.asarray(speed)*dt)
    candidate = np.clip(q+dq, limits[:, 0]+1e-5, limits[:, 1]-1e-5)
    return candidate, {'position_error_m': float(np.linalg.norm(target[0]-position)),
                       'orientation_error_rad': float(np.linalg.norm(Rotation.from_matrix(target[1] @ Rw.T).as_rotvec()))}
