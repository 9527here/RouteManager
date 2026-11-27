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
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id, msg.header.stamp = parent, child, t
    (
        msg.transform.translation.x,
        msg.transform.translation.y,
        msg.transform.translation.z,
    ) = data["position"]
    (
        msg.transform.rotation.x,
        msg.transform.rotation.y,
        msg.transform.rotation.z,
        msg.transform.rotation.w,
    ) = data["orientation"]
    return msg


class Frames:
    def __init__(self, w, scan):
        from pxr import Usd, UsdGeom, UsdPhysics

        self.w = w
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

    def publish(self, bridge, t, static=False):
        if static:
            bridge.static.publish(
                TFMessage(
                    transforms=[
                        transform(parent, child, m, t)
                        for child, (parent, m) in self.fixed.items()
                    ]
                )
            )
        poses = self.w.arm.get_link_transforms()[0]
        by_name = {n: matrix(poses[i]) for n, i in self.w.links.items()}
        base = by_name["base_link"]
        edges = [transform("map", "base_link", base, t)]
        for child, parent in self.dynamic.items():
            edges.append(
                transform(
                    parent, child, np.linalg.solve(by_name[parent], by_name[child]), t
                )
            )
        ground = np.eye(4)
        ground[:2, 3] = base[:2, 3]
        yaw = np.arctan2(base[1, 0], base[0, 0])
        ground[:3, :3] = Rotation.from_euler("z", yaw).as_matrix()
        edges.append(
            transform("base_link", "ground_reference", np.linalg.solve(base, ground), t)
        )
        bridge.tf.publish(TFMessage(transforms=edges))
