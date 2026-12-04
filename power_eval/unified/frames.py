"""从同一物理帧的刚体位姿构造唯一的 TF 树，固定安装关系只读组合 USD。"""

import numpy as np
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage

from .contract import ROLES


def matrix(values):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat(values[3:]).as_matrix()
    m[:3, 3] = values[:3]
    return m


def as_pose(m):
    return {
        "position": m[:3, 3].tolist(),
        "orientation": Rotation.from_matrix(m[:3, :3]).as_quat().tolist(),
    }


def transform(parent, child, m, t):
    data = as_pose(m)
    return pose_message(parent, child, data["position"], data["orientation"], t)


def pose_message(parent, child, position, orientation, t):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id, msg.header.stamp = parent, child, t
    (
        msg.transform.translation.x,
        msg.transform.translation.y,
        msg.transform.translation.z,
    ) = position
    (
        msg.transform.rotation.x,
        msg.transform.rotation.y,
        msg.transform.rotation.z,
        msg.transform.rotation.w,
    ) = orientation
    return msg


class Frames:
    def __init__(self, w, scan, *, robot_local_tf=False):
        from pxr import Usd, UsdGeom, UsdPhysics

        self.w = w
        self.robot_local_tf = robot_local_tf
        cache = UsdGeom.XformCache()
        self.fixed = {}
        self.dynamic = {}
        self.cameras = {}
        paths = {
            p: w.arm.shared_metatype.link_names[i]
            for i, p in enumerate(w.arm.link_paths[0])
        }
        fixed_pairs = set()
        for prim in Usd.PrimRange(w.root):
            if prim.IsA(UsdPhysics.FixedJoint):
                joint = UsdPhysics.Joint(prim)
                a, b = (
                    joint.GetBody0Rel().GetTargets(),
                    joint.GetBody1Rel().GetTargets(),
                )
                if a and b:
                    fixed_pairs.add(frozenset((str(a[0]), str(b[0]))))
        for p in Usd.PrimRange(w.root):
            path = str(p.GetPath())
            if not (
                path in paths
                or p.IsA(UsdGeom.Camera)
                or p.GetName() in ("front_lidar_mount_frame", "rear_lidar_mount_frame")
            ):
                continue
            if paths.get(path) == "base_link":
                continue
            ancestor = p.GetParent()
            while ancestor and str(ancestor.GetPath()) not in paths:
                ancestor = ancestor.GetParent()
            if not ancestor:
                raise RuntimeError("传感器或刚体找不到安装父帧 " + path)
            parent_path = str(ancestor.GetPath())
            parent = paths[parent_path]
            local = np.asarray(
                cache.GetLocalToWorldTransform(p)
                * cache.GetLocalToWorldTransform(ancestor).GetInverse()
            ).T.copy()
            if p.IsA(UsdGeom.Camera):
                role = ROLES[p.GetAttribute("routeManager:role").Get()]
                self.cameras[role] = p
                self.fixed[role + "_optical"] = (
                    parent,
                    local @ np.diag([1.0, -1.0, -1.0, 1.0]),
                )
            elif path not in paths:
                self.fixed[p.GetName()] = (parent, local)
            elif frozenset((path, parent_path)) in fixed_pairs:
                self.fixed[paths[path]] = (parent, local)
            else:
                self.dynamic[paths[path]] = parent
        # CAD 给出安装系。测量轴取面向车前／车后的仿真参考配置，外参随产品交付。
        for side, offset in scan["mount_to_measurement"].items():
            mount = side + "_lidar_mount_frame"
            if mount not in self.fixed:
                raise RuntimeError("缺少雷达安装 " + mount)
            r = matrix([*offset["position"], *offset["orientation"]])
            self.fixed[side + "_lidar"] = (mount, r)
        if set(self.cameras) != set(ROLES.values()):
            raise RuntimeError("R4 七路相机角色不匹配")
        self.base_index = w.links["base_link"]
        self.dynamic_edges = tuple(self.dynamic.items())
        self.parent_indices = np.array([w.links[parent] for _, parent in self.dynamic_edges], dtype=np.intp)
        self.child_indices = np.array([w.links[child] for child, _ in self.dynamic_edges], dtype=np.intp)

    def publish(self, bridge, t, static=False, only_subscribed=False):
        if static:
            bridge.static.publish(
                TFMessage(
                    transforms=[
                        transform(parent, child, m, t)
                        for child, (parent, m) in self.fixed.items()
                    ]
                )
            )
        if only_subscribed and not bridge.tf.get_subscription_count():
            return
        poses = self.w.arm.get_link_transforms()[0]
        rotations = Rotation.from_quat(poses[:, 3:])
        matrices = rotations.as_matrix()
        # 刚体逆变换只需转置旋转矩阵。一次批量计算所有相对位姿。
        parent_inverse = matrices[self.parent_indices].transpose(0, 2, 1)
        offsets = poses[self.child_indices, :3].astype(float) - poses[self.parent_indices, :3]
        translations = (parent_inverse @ offsets[..., None])[..., 0]
        orientations = Rotation.from_matrix(parent_inverse @ matrices[self.child_indices]).as_quat()
        base_pose = poses[self.base_index]
        base_matrix = matrices[self.base_index]
        edges = [
            pose_message(parent, child, position, orientation, t)
            for (child, parent), position, orientation in zip(
                self.dynamic_edges, translations.tolist(), orientations.tolist(), strict=True
            )
        ]
        # 真机接口的 TF 树从底盘开始，世界系底盘位姿由评测真值接口提供。
        if not self.robot_local_tf:
            edges.insert(0, pose_message("map", "base_link", base_pose[:3].tolist(),
                                         rotations[self.base_index].as_quat().tolist(), t))
        yaw = np.arctan2(base_matrix[1, 0], base_matrix[0, 0])
        ground_rotation = Rotation.from_euler("z", yaw).as_matrix()
        ground_offset = base_matrix.T @ np.array([0.0, 0.0, -base_pose[2]])
        ground_quat = Rotation.from_matrix(base_matrix.T @ ground_rotation).as_quat()
        edges.append(pose_message("base_link", "ground_reference", ground_offset.tolist(),
                                  ground_quat.tolist(), t))
        bridge.tf.publish(TFMessage(transforms=edges))
