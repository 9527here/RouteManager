"""H012 固定单右臂、两枚独立弹簧按钮与物理接触反馈。"""
import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import PadKinematics
from .protocol import ASSETS, BUTTONS, CONTROL_HZ, GRIPPER_ANGLE, JOINTS, NOMINAL, PHYSICS_HZ, initial_arm


def mounting_panel(stage, center, quat, half_hole):
    from pxr import Gf, UsdGeom, UsdPhysics
    panel = UsdGeom.Xform.Define(stage, "/World/Panel")
    panel.AddTranslateOp().Set(Gf.Vec3d(*center))
    panel.AddOrientOp().Set(Gf.Quatf(float(quat[3]),Gf.Vec3f(*quat[:3])))
    half_width,half_height = .0275,.0525
    # 两个贯穿安装孔容纳按钮的 22 mm 安装筒。整块实心碰撞盒会把已固定的按钮顶离锚点。
    rectangles = [(-half_width,-half_hole,-half_height,half_height),
                  (half_hole,half_width,-half_height,half_height)]
    for lower,upper in ((-half_height,-.030-half_hole),(-.030+half_hole,.030-half_hole),
                        (.030+half_hole,half_height)):
        rectangles.append((-half_hole,half_hole,lower,upper))
    for i,(left,right,bottom,top) in enumerate(rectangles):
        bar = UsdGeom.Cube.Define(stage,f"/World/Panel/Section{i}")
        bar.CreateSizeAttr(1.)
        bar.AddTranslateOp().Set(Gf.Vec3d(0,(left+right)/2,(bottom+top)/2))
        bar.AddScaleOp().Set(Gf.Vec3f(.010,right-left,top-bottom))
        bar.CreateDisplayColorAttr([Gf.Vec3f(.32,.38,.39)])
        UsdPhysics.CollisionAPI.Apply(bar.GetPrim())


class ButtonWorld:
    def __init__(self, app, robot, rgb=False, background=None, scene_file=None):
        import omni.physx
        from isaacsim.core.experimental.utils import app as app_utils, stage as stage_utils
        from isaacsim.core.simulation_manager import SimulationManager
        from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdLux, UsdPhysics

        self.app, self.sim = app, SimulationManager
        self.sim.switch_physics_engine("physx")
        stage_utils.create_new_stage()
        self.stage = stage = stage_utils.get_current_stage()
        world = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(world.GetPrim())
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        root = UsdGeom.Xform.Define(stage, "/World/Robot").GetPrim()
        root.GetReferences().AddReference(str(robot))
        # 源模型自带真机话题与脚本图。这个独立基准只从策略动作接收控制。
        graph = stage.GetPrimAtPath("/World/Robot/ROS2")
        if graph:
            graph.SetActive(False)
        self.kin = PadKinematics(stage, root)
        self.pad_name = "right_gripper_right_pad_link"
        self.ids = np.array([0], dtype=np.uint32)
        self.sim.setup_simulation(dt=1 / PHYSICS_HZ)
        self.sim.enable_gpu_dynamics(False)
        # RGB 在 CPU PhysX 上从实时 USD 读位姿，避免嵌套连杆保留上帧的 Fabric 世界覆盖。
        self.sim.enable_fabric(not rgb)
        app_utils.play(commit=True)
        app.update()
        calibration = self.sim.get_physics_sim_view().create_articulation_view("/World/Robot/Physics/right_fixed_base_joint")
        names = list(calibration.shared_metatype.dof_names)
        self.indices = [names.index(name) for name in JOINTS]
        self.targets = np.zeros((1, len(names)), dtype=np.float32)
        self.targets[0, self.indices] = NOMINAL
        self.targets[0, names.index("right_gripper_joint")] = GRIPPER_ANGLE
        calibration.set_dof_positions(self.targets, self.ids)
        calibration.set_dof_position_targets(self.targets, self.ids)
        calibration.set_dof_velocities(np.zeros_like(self.targets), self.ids)
        self.sim.step(steps=140)
        self.hand_reset = np.asarray(calibration.get_dof_positions()).copy()
        self.command_template = self.targets.copy()
        self.kin.bind(calibration, calibration.get_dof_positions()[0, self.indices], self.pad_name)
        del calibration
        app_utils.stop(commit=True)
        app.update()
        nominal_tip, self.orientation = self.kin.forward(NOMINAL)
        self.forward = self.kin.press_axis
        up = np.array([0., 0., 1.])
        up -= self.forward * np.dot(up, self.forward)
        up /= np.linalg.norm(up)
        x = -self.forward
        rotation = Rotation.from_matrix(np.column_stack((x, np.cross(up, x), up)))
        quat = rotation.as_quat()
        self.centers = {}
        self.surface_local = {}
        profile = json.loads((ASSETS/"reference_profile.json").read_text())["button"]
        self.panel_center = nominal_tip + self.forward * 0.035
        for key, offset in (("green", 0.030), ("red", -0.030)):
            surface = self.panel_center + offset * up
            self.centers[key] = surface
            prefix = f"/World/{key}"
            surface_local = next(row["surface_local"] for row in json.loads((ASSETS/"catalog.json").read_text())
                                 if row["id"] == BUTTONS[key])
            self.surface_local[key] = surface_local
            anchor = surface - rotation.apply(surface_local)
            obj = UsdGeom.Xform.Define(stage, prefix)
            obj.GetPrim().GetReferences().AddReference(str(ASSETS / (BUTTONS[key] + ".usda")))
            obj.AddTranslateOp().Set(Gf.Vec3d(*anchor))
            obj.AddOrientOp().Set(Gf.Quatf(float(quat[3]), Gf.Vec3f(*quat[:3])))
            mount = UsdPhysics.FixedJoint.Get(stage, prefix + "/Joints/Mount")
            mount.CreateBody0Rel().SetTargets([])
            mount.CreateLocalPos0Attr(Gf.Vec3f(*anchor))
            mount.CreateLocalRot0Attr(Gf.Quatf(float(quat[3]), Gf.Vec3f(*quat[:3])))
            for body in ("Base", "Cap"):
                PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(prefix + "/" + body)).CreateThresholdAttr(0.)
        mounting_panel(stage,self.panel_center+self.forward*.030,quat,profile["mount_diameter_m"]/2+.001)
        for prim in Usd.PrimRange(root):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
            if prim.IsA(UsdPhysics.RevoluteJoint):
                drive = UsdPhysics.DriveAPI.Get(prim, "angular")
                if drive:
                    q = self.command_template[0, names.index(prim.GetName())] if prim.GetName() in names else 0.
                    drive.GetTargetPositionAttr().Set(float(np.rad2deg(q)))
        light = UsdLux.DomeLight.Define(stage, "/World/Lighting")
        light.CreateIntensityAttr(1100.)
        fill = UsdLux.DistantLight.Define(stage, "/World/Fill")
        fill.CreateIntensityAttr(1300.)
        fill.AddRotateXYZOp().Set(Gf.Vec3f(30., -45., -20.))
        self.background = {"mode": "fixed"}
        if background:
            from .visuals import apply_background
            self.background = apply_background(stage, background, self.panel_center)
        self.camera_rig = None
        if rgb:
            from .visuals import CameraRig
            self.camera_rig = CameraRig(stage, root, self.panel_center)
        if scene_file:
            stage.GetRootLayer().Export(str(Path(scene_file).resolve()))
        app_utils.play(commit=True)
        app.update()
        views = self.sim.get_physics_sim_view()
        self.arm = views.create_articulation_view("/World/Robot/Physics/right_fixed_base_joint")
        if self.arm.count != 1 or not self.arm.shared_metatype.fixed_base:
            raise RuntimeError("没有读到一台固定基座的 H012 单右臂")
        names = list(self.arm.shared_metatype.dof_names)
        self.indices = [names.index(name) for name in JOINTS]
        self.pad_index = list(self.arm.shared_metatype.link_names).index(self.pad_name)
        self.buttons = {k: views.create_articulation_view(f"/World/{k}/Base") for k in BUTTONS}
        if any(v.count != 1 or list(v.shared_metatype.dof_names) != ["button_slide"] for v in self.buttons.values()):
            raise RuntimeError("按钮物理视图与资产不匹配")
        self.contact = {}
        self.forbidden = set()
        self.sub = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(self._on_contact)
        app_utils.pause(commit=True)
        self.press_m = profile["switch_travel_m"]
        self.release_m = 0.0005
        self.retreat_m = 0.012
        self.effect_ns = 0

    def _on_contact(self, headers, data):
        from pxr import PhysicsSchemaTools
        for h in headers:
            if not h.num_contact_data:
                continue
            a, b = (str(PhysicsSchemaTools.intToSdfPath(x)) for x in (h.actor0, h.actor1))
            if b.startswith("/World/Robot/"):
                a, b = b, a
            if not a.startswith("/World/Robot/") or b.startswith("/World/Robot/"):
                continue
            impulse = max(np.linalg.norm(data[i].impulse) for i in
                          range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data))
            if impulse <= 1e-8:
                continue
            key = b.split("/")[2] if b.startswith("/World/") else ""
            if a.endswith("_pad_link") and key in self.buttons and b.endswith("/Cap"):
                self.contact[key] = max(float(impulse), self.contact.get(key, 0.))
            else:
                self.forbidden.add((a.rsplit("/", 1)[-1], b))

    def q(self):
        return np.asarray(self.arm.get_dof_positions())[0, self.indices].copy()

    def tip(self):
        pose = np.asarray(self.arm.get_link_transforms())[0, self.pad_index]
        return pose[:3] + Rotation.from_quat(pose[3:]).apply(self.kin.tip_local)

    def travel(self):
        return {k: -float(v.get_dof_positions()[0, 0]) for k, v in self.buttons.items()}

    def button_face(self,key):
        view = self.buttons[key]
        index = list(view.shared_metatype.link_names).index("Cap")
        pose = view.get_link_transforms()[0,index]
        rotation = Rotation.from_quat(pose[3:])
        return pose[:3]+rotation.apply(self.surface_local[key]),rotation.apply([-1.,0.,0.])

    def clearance(self,key):
        face,direction = self.button_face(key)
        return float(np.dot(face-self.tip(),direction))

    def reset(self, seed, perturbed=False):
        start = initial_arm(seed, perturbed)
        self.targets[:] = self.command_template
        self.targets[0, self.indices] = start
        positions = self.hand_reset.copy()
        positions[0, self.indices] = start
        self.arm.set_dof_positions(positions, self.ids)
        self.arm.set_dof_position_targets(self.targets, self.ids)
        self.arm.set_dof_velocities(np.zeros_like(self.targets), self.ids)
        for button in self.buttons.values():
            zero = np.zeros((1, 1), dtype=np.float32)
            button.set_dof_positions(zero, self.ids)
            button.set_dof_velocities(zero, self.ids)
        self.contact.clear()
        self.forbidden.clear()
        self.sim.step(steps=16)
        travel = self.travel()
        if max(abs(v) for v in travel.values()) > self.release_m or self.forbidden or self.contact:
            raise RuntimeError(f"复位残留接触或按钮未回位 {travel} {self.forbidden} {self.contact}")
        self.reset_q = self.q()
        self.reset_tip = self.tip()
        self.mount_error_mm = {k:float(np.linalg.norm(self.button_face(k)[0]-pos)*1000) for k,pos in self.centers.items()}
        if max(self.mount_error_mm.values()) > self.release_m*1000:
            raise RuntimeError(f"按钮实际表面偏离台架安装位 {self.mount_error_mm} mm")
        if np.linalg.norm(self.reset_tip - self.kin.forward(self.reset_q)[0]) > .002:
            raise RuntimeError("复位实测指垫与物理关节轴 FK 的偏差超过 2 mm")
        if np.max(np.abs(self.reset_q - start)) > .025:
            raise RuntimeError("右臂复位位置反馈超差")
        return self.reset_q.copy()

    def advance(self, joint_target):
        self.forbidden.clear()
        self.targets[0, self.indices] = joint_target
        self.arm.set_dof_position_targets(self.targets, self.ids)
        self.peak = {k: 0. for k in BUTTONS}
        self.loaded_peak = {k: 0. for k in BUTTONS}
        self.impulses = {}
        for substep in range(PHYSICS_HZ // CONTROL_HZ):
            self.contact.clear()
            self.sim.step(steps=1)
            if substep == 0:
                self.effect_ns = time.perf_counter_ns()
            for key, travel in self.travel().items():
                if not np.isfinite(travel):
                    raise RuntimeError("按钮行程反馈包含非有限数值")
                self.peak[key] = max(self.peak[key], travel)
                if key in self.contact:
                    self.loaded_peak[key] = max(self.loaded_peak[key], travel)
                    self.impulses[key] = max(self.impulses.get(key, 0.), self.contact[key])
        state = self.q()
        if not np.isfinite(state).all() or not np.isfinite(self.tip()).all():
            raise RuntimeError("机械臂反馈包含非有限数值")
        return state

    def images(self):
        if self.camera_rig is None:
            return {}
        return self.camera_rig.capture(self.arm)

    def close(self):
        self.sub = None
        if self.camera_rig is not None:
            self.camera_rig.close()
