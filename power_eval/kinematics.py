"""从本次 USD 的关节锚点和实际指垫碰撞网格建立固定台架运动学。"""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .protocol import JOINTS


class PadKinematics:
    @classmethod
    def from_feedback(cls, joint_frames, limits, poses, q, tip, rotation):
        """外部 ROS 客户端用同一采样时刻的 TF 与关节角建立局部 IK。"""
        chain = cls.__new__(cls)
        chain.limits = np.asarray(limits)
        chain.reference_q = np.asarray(q)
        chain.tip, chain.reference_rotation = tip, rotation
        chain.origins, chain.axes = [], []
        for parent, local_point, local_axis in joint_frames:
            frame = poses[parent]
            chain.origins.append(frame[:3,:3] @ local_point + frame[:3,3])
            chain.axes.append(frame[:3,:3] @ local_axis)
        return chain

    def __init__(self, stage, root):
        from pxr import Usd, UsdGeom, UsdPhysics
        prims = {p.GetName(): p for p in Usd.PrimRange(root)
                 if p.IsA(UsdPhysics.Joint) or p.HasAPI(UsdPhysics.RigidBodyAPI)}
        cache = UsdGeom.XformCache()
        self.joint_frames, self.limits = [], []
        for name in JOINTS:
            joint = UsdPhysics.RevoluteJoint(prims[name])
            parent = stage.GetPrimAtPath(joint.GetBody0Rel().GetTargets()[0])
            axis = np.eye(3)["XYZ".index(joint.GetAxisAttr().Get())]
            local = joint.GetLocalRot0Attr().Get()
            local_rotation = Rotation.from_quat([*local.GetImaginary(), local.GetReal()])
            self.joint_frames.append((parent.GetName(), np.array(joint.GetLocalPos0Attr().Get()),
                                      local_rotation.apply(axis)))
            self.limits.append(np.deg2rad([joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()]))
        pad = prims["right_gripper_right_pad_link"]
        mesh = next(p for p in Usd.PrimRange(pad) if p.HasAPI(UsdPhysics.CollisionAPI))
        world = np.asarray(cache.GetLocalToWorldTransform(mesh)).T
        if mesh.IsA(UsdGeom.Mesh):
            vertices = np.asarray(UsdGeom.Mesh(mesh).GetPointsAttr().Get())
        elif mesh.IsA(UsdGeom.Cube):
            from itertools import product
            vertices = np.asarray(list(product((-0.5, 0.5), repeat=3))) * UsdGeom.Cube(mesh).GetSizeAttr().Get()
        else:
            raise ValueError(f"未识别的 H012 指垫碰撞形状 {mesh.GetPath()} {mesh.GetTypeName()}")
        points = vertices @ world[:3, :3].T + world[:3, 3]
        # 单右臂交付的零位指垫沿世界 +X 伸出，参考点取真实碰撞垫的前端面。
        pad_world = np.asarray(cache.GetLocalToWorldTransform(pad)).T
        self.pad_vertices = np.linalg.solve(pad_world[:3, :3], (points - pad_world[:3, 3]).T).T
        self.pad_reference = Rotation.from_matrix(pad_world[:3, :3]).as_matrix()
        self.limits = np.asarray(self.limits)

    def bind_joints(self, view, q):
        # 交付 USD 的展示姿态和零关节时 PhysX 连杆坐标不同。轴与指垫必须取自同一物理帧。
        link = dict(zip(view.shared_metatype.link_names, np.asarray(view.get_link_transforms())[0], strict=True))
        self.origins, self.axes = [], []
        for parent, origin, axis in self.joint_frames:
            pose = link[parent]
            rot = Rotation.from_quat(pose[3:])
            self.origins.append(pose[:3] + rot.apply(origin))
            self.axes.append(rot.apply(axis))
        self.reference_q = q.copy()
        return link

    def bind(self, view, q, pad_name):
        link = self.bind_joints(view, q)
        pad = link[pad_name]
        rot = Rotation.from_quat(pad[3:])
        self.reference_rotation = rot.as_matrix() @ self.pad_reference.T
        # 张开的右指垫由内表面承载。斜向接近使金属连杆避开按钮帽，基座和面板仍参加碰撞。
        forward = self.reference_rotation[:, 0]
        inward = link["right_gripper_left_pad_link"][:3] - pad[:3]
        inward = inward - forward * np.dot(inward, forward)
        inward /= np.linalg.norm(inward)
        self.press_axis = forward * 0.64 + inward * np.sqrt(1 - 0.64**2)
        support = self.pad_vertices @ rot.inv().apply(self.press_axis)
        self.tip_local = self.pad_vertices[support >= support.max() - 0.0004].mean(axis=0)
        self.tip = pad[:3] + rot.apply(self.tip_local)

    def forward(self, q):
        rotation = np.eye(3)
        offset = np.zeros(3)
        for origin, axis, angle in zip(self.origins, self.axes, q - self.reference_q, strict=True):
            joint = Rotation.from_rotvec(axis * angle).as_matrix()
            offset += rotation @ (origin - joint @ origin)
            rotation = rotation @ joint
        return rotation @ self.tip + offset, rotation @ self.reference_rotation

    def inverse(self, target, orientation, seed):
        def residual(q):
            point, rot = self.forward(q)
            return np.r_[point - target, 0.15 * Rotation.from_matrix(rot @ orientation.T).as_rotvec()]
        lo, hi = self.limits.T
        fit = least_squares(residual, np.clip(seed, lo, hi), bounds=(lo, hi), max_nfev=55,
                            ftol=1e-10, xtol=1e-10, gtol=1e-10)
        if np.linalg.norm(fit.fun[:3]) > 0.001 or np.linalg.norm(fit.fun[3:]) > 0.003:
            raise ValueError("末端目标在当前限位内没有满足精度的 IK 解")
        return fit.x
