"""以同一自由底盘 articulation 连续行驶、驻车和操作。位置与柜体状态均从物理反馈读取。"""

import json
import math
import time
from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

from power_eval.kinematics import PadKinematics
from power_eval.protocol import JOINTS, PHYSICS_HZ, atomic_json
from scripts.h012_swerve_embedded import Controller, wrap
from swerve_base import BaseSettlingWindow

from .scene import CABINET_PRIM, FLOOR, HALL, ROBOT_PRIM


class FactoryWorld:
    def __init__(self, app, scene_file, start, gui=False, *, physics_hz=PHYSICS_HZ):
        import omni.physx
        import omni.usd
        from isaacsim.core.experimental.utils import app as clock
        from isaacsim.core.simulation_manager import SimulationManager
        from pxr import PhysxSchema, Usd, UsdPhysics

        self.app, self.sim = app, SimulationManager
        self.gui = gui
        self.last_preview = 0.0
        self.sim.switch_physics_engine("physx")
        ctx = omni.usd.get_context()
        if not ctx.open_stage(str(scene_file.resolve())):
            raise RuntimeError("工厂场景打开失败")
        for _ in range(8):
            app.update()
        self.stage = ctx.get_stage()
        self.root = self.stage.GetPrimAtPath(ROBOT_PRIM)
        self.environment_contacts = set()
        self.control_contacts = {}
        self.contact_by_link = {}
        self.allowed_control = None
        self.allowed_buttons = set()
        self.pads = {"right_gripper_left_pad_link", "right_gripper_right_pad_link"}
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            # 起始点只在首次建立物理视图前设置，导航过程中完全由车轮驱动。
            carrier = self.stage.GetPrimAtPath("/World/Carrier")
            carrier.GetAttribute("xformOp:translate").Set((float(start[0]), float(start[1]), 0.0))
            carrier.GetAttribute("xformOp:rotateZ").Set(float(start[2]))
            self.root.GetChild("ROS2").SetActive(False)
            from .indicator import GRAPH

            graph = self.stage.GetPrimAtPath(GRAPH)
            if graph:
                graph.SetActive(False)  # 暂停时间线逐物理步评测时只用行程读回，避免两个回路同时写灯。
            for prim in Usd.PrimRange(self.root):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        self.kin = PadKinematics(self.stage, self.root)
        self.sim.setup_simulation(dt=1 / physics_hz)
        self.sim.enable_gpu_dynamics(False)
        self.sim.enable_fabric(False)
        for _ in range(5):
            app.update()
        clock.play(commit=True)
        app.update()
        physics = self.sim.get_physics_sim_view()
        self.arm = physics.create_articulation_view(ROBOT_PRIM + "/Geometry/base_link")
        if self.arm.count != 1 or self.arm.max_dofs != 49:
            raise ValueError("需要 H012 R4 的完整自由底盘和 49 个关节")
        self.links = {name: i for i, name in enumerate(self.arm.shared_metatype.link_names)}
        self.names = list(self.arm.shared_metatype.dof_names)
        self.joints = [self.names.index(n) for n in JOINTS]
        self.ids = np.array([0], np.int32)
        home = dict(
            zip(
                self.root.GetAttribute("routeManager:homeJointNames").Get(),
                self.root.GetAttribute("routeManager:homeJointPositions").Get(),
                strict=True,
            )
        )
        self.targets = np.array([[home[n] for n in self.names]], np.float32)
        self.arm.set_dof_positions(self.targets, self.ids)
        self.arm.set_dof_velocities(self.targets * 0, self.ids)
        self.arm.set_dof_position_targets(self.targets, self.ids)
        self.sub = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(
            self._on_contact
        )
        self.sim.step(steps=round(.75 * physics_hz))
        clock.pause(commit=True)
        cfg = json.loads(self.root.GetAttribute("routeManager:mobileConfig").Get())
        self.drive = Controller(cfg)
        self.steer = [self.names.index(m["steering_joint"]) for m in cfg["modules"]]
        self.wheels = [self.names.index(m["wheel_joint"]) for m in cfg["modules"]]
        self.transport = {self.names.index(n): v for n, v in cfg["transport_arm_home"].items()}
        self.link_boxes = self._collision_boxes()

    def _on_contact(self, headers, records):
        from pxr import PhysicsSchemaTools

        for h in headers:
            if not h.num_contact_data:
                continue
            a, b = [str(PhysicsSchemaTools.intToSdfPath(i)) for i in (h.actor0, h.actor1)]
            sa, sb = [str(PhysicsSchemaTools.intToSdfPath(i)) for i in (h.collider0, h.collider1)]
            if b.startswith(ROBOT_PRIM + "/"):
                a, b, sa, sb = b, a, sb, sa
            if (
                not a.startswith(ROBOT_PRIM + "/")
                or b.startswith(ROBOT_PRIM + "/")
                or sb == FLOOR
                or b == FLOOR
            ):
                continue
            strength = max(
                float(np.linalg.norm(records[i].impulse))
                for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)
            )
            if strength <= 1e-8:
                continue
            finger = a.rsplit("/", 1)[-1]
            # 旧柜 Btn05 原接触记录中内指与指垫均接触帽面。分别计量，仍由指垫正冲量判有效按压。
            if (b == self.allowed_control or b in self.allowed_buttons) and finger in self.pads | {
                "right_gripper_left_in_link",
                "right_gripper_right_in_link",
            }:
                self.contact_by_link[finger] = max(strength, self.contact_by_link.get(finger, 0.0))
                if finger in self.pads:
                    self.control_contacts[b] = max(strength, self.control_contacts.get(b, 0.0))
            elif sb.startswith((HALL + "/", CABINET_PRIM + "/", "/World/Devices/", "/World/D3/")) or b.startswith((CABINET_PRIM + "/", "/World/Devices/", "/World/D3/")):
                self.environment_contacts.add((a, sb))

    def q(self):
        return self.arm.get_dof_positions()[0, self.joints].copy()

    def command_arm(self, joints):
        self.targets[0, self.joints] = joints
        self.arm.set_dof_position_targets(self.targets, self.ids)

    def close(self):
        self.sub = None

    def _collision_boxes(self):
        from pxr import Usd, UsdGeom, UsdPhysics

        cache = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"], False, True
        )
        indices, local = [], []
        for p in Usd.PrimRange(self.root, Usd.TraverseInstanceProxies()):
            if (
                not p.HasAPI(UsdPhysics.CollisionAPI)
                or UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is False
            ):
                continue
            link = p
            while link and not link.HasAPI(UsdPhysics.RigidBodyAPI):
                link = link.GetParent()
            if not link or link.GetName() not in self.links:
                raise ValueError(f"机器人碰撞体缺刚体变换 {p.GetPath()}")
            box = cache.ComputeRelativeBound(p, link).ComputeAlignedRange()
            if box.IsEmpty():
                raise ValueError(f"机器人碰撞包络为空 {p.GetPath()}")
            indices.append(self.links[link.GetName()])
            local.append(list(product(*zip(box.GetMin(), box.GetMax()))))
        if not indices:
            raise ValueError("机器人碰撞包络为空")
        return np.array(indices), np.array(local)

    def shape_bounds(self):
        ids, local = self.link_boxes
        poses = self.arm.get_link_transforms()[0, ids]
        rotations = Rotation.from_quat(poses[:, 3:]).as_matrix()
        points = np.einsum("nij,nkj->nki", rotations, local) + poses[:, None, :3]
        return points.min(axis=1), points.max(axis=1)

    def pose(self):
        root = self.arm.get_root_transforms()[0]
        x, y, z, w = root[3:]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return np.array([float(root[0]), float(root[1]), yaw])

    def set_base_velocity(self, vx=0.0, wz=0.0, vy=0.0):
        q = self.arm.get_dof_positions()[0]
        qd = self.arm.get_dof_velocities()[0]
        root = self.arm.get_root_transforms()[0]
        angles, speeds, phase = self.drive.update(
            self.sim.get_simulation_time(),
            time.monotonic(),
            (vx, vy, wz),
            self.names,
            q,
            qd,
            root[3:],
            root[:3],
        )
        self.targets[0, self.steer] = angles
        self.arm.set_dof_position_targets(self.targets, self.ids)
        velocities = self.arm.get_dof_velocity_targets().copy()
        velocities[0, self.wheels] = speeds
        self.arm.set_dof_velocity_targets(velocities, self.ids)
        return phase

    def ensure_clear(self):
        if self.gui and time.monotonic() - self.last_preview > 0.12:
            # 手动步进中时间线保持暂停，只刷新视口和用户输入。
            import omni.physx

            self.last_preview = time.monotonic()
            stamp = self.sim.get_simulation_time()
            omni.physx.get_physx_interface().update_transformations(False, True, True, False)
            self.app.update()
            if not self.app.is_running() or self.sim.get_simulation_time() != stamp:
                raise RuntimeError("评测窗口已关闭或物理时钟被外部推进")
        if self.environment_contacts:
            raise RuntimeError(f"检测到非目标物理接触 {sorted(self.environment_contacts)[:3]}")


class Navigator:
    def __init__(self, world, grid, output):
        self.w, self.grid, self.output = world, grid, output
        self.last_progress = 0.0
        self.trace = []
        self.plan = []
        self.transitions = []
        lo, hi = world.shape_bounds()
        center = world.pose()[:2]
        half = np.maximum(center - lo.min(axis=0)[:2], hi.max(axis=0)[:2] - center)
        self.half = half
        self.blocked = grid.blocked(half + 0.09)
        self.integral = np.pad(grid.occupied.astype(np.int32), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        self.yaw = float(world.pose()[2])
        self.max_yaw_error = 0.0
        self.max_cross_error = 0.0

    def sample(self):
        w = self.w
        pose = w.pose()
        q = w.arm.get_dof_positions()[0]
        if any(abs(wrap(q[i] - target)) > 0.08 for i, target in w.transport.items()):
            raise RuntimeError("收臂运输姿态超出互锁范围")
        lo, hi = w.shape_bounds()
        a = np.floor((lo[:, :2] - self.grid.origin) / self.grid.resolution).astype(int)
        b = np.ceil((hi[:, :2] - self.grid.origin) / self.grid.resolution).astype(int)
        if np.any(a < 0) or np.any(b > self.grid.occupied.shape[::-1]):
            raise RuntimeError("机器人驶出地图")
        ii = self.integral
        hits = ii[b[:, 1], b[:, 0]] - ii[a[:, 1], b[:, 0]] - ii[b[:, 1], a[:, 0]] + ii[a[:, 1], a[:, 0]]
        if hits.any():
            raise RuntimeError("实测全身碰撞体投影进入设备占地")
        w.ensure_clear()
        delta = abs(wrap(pose[2] - self.yaw))
        self.max_yaw_error = max(self.max_yaw_error, delta)
        if delta > math.radians(3.0):
            raise RuntimeError(f"底盘朝向偏差 {math.degrees(delta):.2f}°")
        t = w.sim.get_simulation_time()
        if not self.trace or t - self.trace[-1][0] >= 0.095:
            self.trace.append([t, *pose.tolist(), *q[w.wheels].tolist()])
        return pose

    def advance(self, vx, vy):
        w = self.w
        if (self.output / "STOP").exists():
            w.set_base_velocity()
            raise InterruptedError("用户停止导航")
        phase = w.set_base_velocity(vx, vy=vy)
        wall = time.monotonic()
        if wall - self.last_progress > 2.0:
            self.last_progress = wall
            q = w.arm.get_dof_positions()[0]
            atomic_json(
                self.output / "progress.json",
                {
                    "phase": phase,
                    "sim_time_s": w.sim.get_simulation_time(),
                    "base_xy_yaw_rad": w.pose().tolist(),
                    "steering_rad": q[w.steer].tolist(),
                    "steering_targets_rad": w.targets[0, w.steer].tolist(),
                    "wheel_q_rad": q[w.wheels].tolist(),
                    "applied_velocity": w.drive.applied,
                    "goal_segment": self.current_end,
                    "measured_wheel_velocity": w.arm.get_dof_velocities()[0, w.wheels].tolist(),
                },
            )

        if not self.transitions or self.transitions[-1][1] != phase:
            self.transitions.append([w.sim.get_simulation_time(), phase])
        w.sim.step(steps=4)
        w.ensure_clear()

    def stop(self):
        w = self.w
        window = BaseSettlingWindow()
        begin = w.sim.get_simulation_time()
        while w.sim.get_simulation_time() - begin < 8.0:
            self.advance(0.0, 0.0)
            p = self.sample()
            q = w.arm.get_dof_positions()[0]
            status = window.update(w.sim.get_simulation_time(), p, q[w.steer], q[w.wheels])
            if status["settled"] and max(abs(v) for v in w.drive.applied) < 0.0001:
                return status
        raise RuntimeError(f"底盘未能停稳 {status}")

    def segment(self, end):
        w = self.w
        start = w.pose()[:2]
        delta = np.asarray(end) - start
        axis = int(np.argmax(abs(delta)))
        other = 1 - axis
        budget = abs(delta[axis]) / 0.09 + 21.0
        begin = w.sim.get_simulation_time()
        counter = 0
        while w.sim.get_simulation_time() - begin < budget:
            pose = w.pose()
            error = end[axis] - pose[axis]
            if abs(error) < 0.009:
                break
            cross = abs(pose[other] - end[other])
            self.max_cross_error = max(self.max_cross_error, cross)
            if cross > 0.12:
                raise RuntimeError(f"直线路段横向偏差 {cross:.3f} m")
            speed = math.copysign(min(0.15, max(0.009, 0.8 * abs(error))), error)
            if axis == 0:
                # 在世界坐标跟踪路线，再转到车身坐标下发。长直道用小幅蟹行修正横偏，
                # 保持柜面朝向；大方向切换仍由原生控制器停轮、限速对舵并验证稳定。
                lateral = np.clip(0.35 * (end[1] - pose[1]), -0.11 * abs(speed), 0.11 * abs(speed))
                c, s = math.cos(pose[2]), math.sin(pose[2])
                self.advance(c * speed + s * lateral, -s * speed + c * lateral)
            else:
                self.advance(0.0, -speed)
            if counter % 5 == 0:
                self.sample()
            counter += 1
        else:
            raise RuntimeError(
                f"导航超时：{start} → {end}，实测 {w.pose()}，舵轮阶段 {self.transitions[-1]}"
            )
        self.stop()
        print("路点", end, "实测", w.pose().tolist(), flush=True)

    def go(self, targets, target_yaw):
        route = [self.w.pose()[:2].tolist()]
        for target in targets:
            route.extend(self.grid.plan(route[-1], target, self.blocked)[1:])
        self.current_end = targets[-1]
        self.plan = route
        self.sample()
        print("规划路点", route, "运输包络半宽", self.half.tolist(), flush=True)
        for end in route[1:]:
            self.current_end = end
            self.segment(end)
        goal = np.asarray(targets[-1])
        for _ in range(2):
            if np.max(np.abs(self.w.pose()[:2] - goal)) > 0.014:
                self.segment(goal)
        settled = self.stop()
        p = self.w.pose()
        error = float(np.linalg.norm(p[:2] - goal))
        yaw_error = abs(math.degrees(wrap(p[2] - target_yaw)))
        if error > 0.027 or yaw_error > 1.5:
            raise RuntimeError(f"驻车超差：{error:.4f} m / {yaw_error:.2f}°")
        return {
            "reached": True,
            "position_error_m": error,
            "heading_error_deg": yaw_error,
            "settled": settled,
            "trace_length_m": float(
                np.linalg.norm(np.diff(np.array(self.trace)[:, 1:3], axis=0), axis=1).sum()
            ),
            # PhysX 滚轮读数跨整圈会回绕，利用约 10 Hz 的实际关节序列恢复累计转角。
            "wheel_rotation_rad": (
                np.unwrap(np.asarray(self.trace)[:, 4:], axis=0)[-1] - self.trace[0][4:]
            ).tolist(),
            "wheel_rotation_method": "unwrapped measured joint positions",
            "max_heading_drift_deg": math.degrees(self.max_yaw_error),
            "max_cross_track_m": self.max_cross_error,
            "transport_half_xy_m": self.half.tolist(),
            "map_margin_m": 0.09,
            "collision_shapes": len(self.w.link_boxes[0]),
        }


class SceneViews:
    def __init__(self, stage):
        import omni.replicator.core as rep

        rep.orchestrator.set_capture_on_play(False)
        self.views = {"Overview": (1400, 900), "Aisle": (1080, 650), "Control": (800, 620)}
        for name in ("Gallery", "SwitchgearAisle"):
            if stage.GetPrimAtPath("/World/Cameras/" + name):
                self.views[name] = (1280, 800)
        self.control = None

    def save(self, world, name, file):
        import omni.physx
        import omni.replicator.core as rep
        from PIL import Image

        initial = world.sim.get_simulation_time()
        omni.physx.get_physx_interface().update_transformations(False, True, True, False)
        # 总览和通道图各拍一次。长途导航期间无需持有这四路渲染产品。
        active = self.control if name == "Control" else None
        if active is None:
            product = rep.create.render_product("/World/Cameras/" + name, self.views[name])
            annot = rep.AnnotatorRegistry.get_annotator("rgb")
            annot.attach([product])
            active = product, annot
            if name == "Control":
                self.control = active
        product, annot = active
        try:
            for i in range(16):
                rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
                if initial != world.sim.get_simulation_time():
                    raise RuntimeError("相机取证期间物理时间发生变化")
                data = annot.get_data()
                image = np.asarray(data["data"] if isinstance(data, dict) else data)
                if i >= 2 and image.ndim == 3 and image[:, :, :3].std() > 4:
                    Image.fromarray(image[:, :, :3]).save(file)
                    return
            raise RuntimeError(f"相机 {name} 未返回可用图像")
        finally:
            if name != "Control":
                annot.detach([product])
                product.destroy()

    def close(self):
        if self.control:
            product, annot = self.control
            annot.detach([product])
            product.destroy()
            self.control = None
