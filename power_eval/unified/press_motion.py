"""由实测预按压位出发，给外部 ROS 客户端生成一条连续的按钮进给轨迹。"""

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation


class PressPathToleranceError(ValueError):
    """连续进给在实测起姿下未通过原有的直线或姿态校验。"""


def press_curve(chain, start, face, axis, orientation, speed_caps):
    origin, _ = chain.forward(start)
    destination = face - 0.0065 * axis
    travel = destination - origin
    abscissa = np.linspace(0.0, 1.0, 17)
    # 在末段密布 IK 样点，整条路径只应用一次启停时间律。
    distance = 1.0 - (1.0 - abscissa) ** 1.5
    joints = [start]
    for fraction in distance[1:]:
        joints.append(
            chain.inverse(origin + fraction * travel, orientation, joints[-1])
        )
    joints = np.asarray(joints)
    if np.max(np.abs(np.diff(joints, axis=0))) > 0.3:
        raise ValueError("按钮进给的 IK 分支不连续")
    path = PchipInterpolator(abscissa, joints, axis=0)
    for s in np.linspace(0.0, 1.0, 65):
        p, rot = chain.forward(path(s))
        expected = origin + (1.0 - (1.0 - s) ** 1.5) * travel
        distance_error = np.linalg.norm(p - expected)
        angle_error = Rotation.from_matrix(rot @ orientation.T).magnitude()
        if distance_error > 0.0015 or angle_error > 0.035:
            raise PressPathToleranceError(
                f"连续按钮轨迹超出指尖直线或姿态容差 "
                f"(s={s:.3f}, {1000 * distance_error:.2f} mm, {np.degrees(angle_error):.2f}°)"
            )
    u = np.linspace(0.0, 1.0, 257)
    s = u**3 * (10.0 - 15.0 * u + 6.0 * u * u)
    ds = 30.0 * u * u * (1.0 - u) ** 2
    # 80 mm/s 是近柜演示的 TCP 速度上界；同时满足交付模型的各轴速度上界。
    normalized = np.abs(path.derivative()(s) * ds[:, None]) / np.asarray(speed_caps)
    tip_speed = np.linalg.norm(travel) * 1.5 * np.sqrt(np.maximum(0.0, 1.0 - s)) * ds
    duration = max(1.2, float(tip_speed.max() / 0.08), float(normalized.max()) * 1.05)
    return path, duration
