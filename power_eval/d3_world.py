"""H012 驻车整机与 D3 储能开关。控制策略只向右臂及夹爪发指令。"""
import json
import math
import os
import time
from types import ModuleType

import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import PadKinematics
from .protocol import JOINTS, PHYSICS_HZ


def transform(pose):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(pose[3:]).as_matrix()
    matrix[:3, 3] = pose[:3]
    return matrix


class KnobWorld:
    def __init__(self, app, package, robot, stage_file, rgb=False, portable=False):
        import omni.physx
        import omni.usd
        from isaacsim.core.experimental.utils import app as clock
        from isaacsim.core.simulation_manager import SimulationManager
        from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

        self.app, self.sim = app, SimulationManager
        self.sim.switch_physics_engine("physx")
        stage = Usd.Stage.CreateInMemory()
        stage.SetStartTimeCode(0.)
        stage.SetEndTimeCode(216000.)
        stage.SetTimeCodesPerSecond(60.)
        world = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(world.GetPrim())
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        cab = UsdGeom.Xform.Define(stage, "/D3").GetPrim()
        cab.GetReferences().AddReference(str(package / "GGD_D3.usda"))
        # 维持交付柜体的坐标、档位驱动和内嵌灯图；安装位来自编号 026 的真实关节。
        script = package/"d3_controls.py"
        module = ModuleType("d3_package_controls")
        module.__file__ = str(script)
        exec(compile(script.read_bytes(),str(script),"exec"),module.__dict__)
        catalog = json.loads((package/"cabinet.json").read_text())
        self.op, = [o for o in catalog["physics"]["operators"] if o["key"]=="Item026"]
        self.handle = "/D3/" + self.op["body"]
        rotor = stage.GetPrimAtPath(self.handle)
        coll = UsdGeom.Cube.Get(stage, self.handle + "/GripCollider")
        if not coll or not rotor.HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError("026 储能开关缺少刚体或把手碰撞体")
        cache = UsdGeom.XformCache()
        local = np.asarray(coll.GetLocalTransformation()).T
        self.grip_center = local[:3, 3].copy()
        self.grip_size = np.linalg.norm(local[:3,:3], axis=0) * coll.GetSizeAttr().Get()
        self.target_deg = float(self.op["positions"][self.op["states"].index("开")])
        parked = UsdGeom.Xform.Define(stage, "/World/Parked")
        parked.AddTranslateOp().Set(Gf.Vec3d(.94, -.37, 0.))
        parked.AddRotateZOp().Set(180.)
        self.root = root = UsdGeom.Xform.Define(stage, "/World/Parked/H012Mobile").GetPrim()
        root.GetReferences().AddReference(str(robot), Sdf.Path("/World/H012Mobile"))
        root.GetChild("ROS2").SetActive(False)
        base = root.GetChild("Geometry").GetChild("base_link")
        pose = cache.GetLocalToWorldTransform(base)
        fix = UsdPhysics.FixedJoint.Define(stage, "/World/Parked/BaseFixture")
        fix.CreateBody1Rel().SetTargets([base.GetPath()])
        fix.CreateExcludeFromArticulationAttr(True)
        fix.CreateLocalPos0Attr(Gf.Vec3f(pose.ExtractTranslation()))
        fix.CreateLocalRot0Attr(Gf.Quatf(pose.ExtractRotationQuat()))
        self.kin = PadKinematics(stage, root)
        self.model = json.loads(root.GetAttribute("routeManager:gripperStrokeModelJson").Get())
        self.ids = np.array([0], np.uint32)
        self.robot_path = str(root.GetPath())
        self.pads = ["right_gripper_left_pad_link", "right_gripper_right_pad_link"]
        self.pad_vertices = {}
        for p in Usd.PrimRange(root):
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.)
                if p.GetName() in self.pads:
                    mesh = next(x for x in Usd.PrimRange(p) if x.HasAPI(UsdPhysics.CollisionAPI))
                    m = np.asarray(cache.GetLocalToWorldTransform(mesh) * cache.GetLocalToWorldTransform(p).GetInverse()).T
                    self.pad_vertices[p.GetName()] = np.asarray(UsdGeom.Mesh(mesh).GetPointsAttr().Get()) @ m[:3,:3].T + m[:3,3]
        self.rig = None
        light = UsdLux.DomeLight.Define(stage, "/World/Light")
        light.CreateIntensityAttr(950.)
        UsdLux.DistantLight.Define(stage, "/World/Fill").CreateIntensityAttr(600.)
        floor = UsdGeom.Cube.Define(stage,"/World/Floor")
        floor.CreateSizeAttr(1.)
        floor.AddTranslateOp().Set(Gf.Vec3d(0,0,-.025))
        floor.AddScaleOp().Set(Gf.Vec3f(5,5,.05))
        floor.CreateDisplayColorAttr([Gf.Vec3f(.34,.35,.36)])
        UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
        phys = UsdPhysics.Scene.Define(stage,"/World/PhysicsScene")
        phys.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1))
        phys.CreateGravityMagnitudeAttr(9.81)
        PhysxSchema.PhysxSceneAPI.Apply(phys.GetPrim()).CreateTimeStepsPerSecondAttr(PHYSICS_HZ)
        existing_archive = portable and stage_file.is_file()
        if not existing_archive:
            stage.GetRootLayer().Export(str(stage_file))
        if portable and not existing_archive:
            # 归档场景引用数据集内部的柜体与整机，随整个数据集移动。
            layer = Sdf.Layer.FindOrOpen(str(stage_file))
            for source in (robot,package/"GGD_D3.usda"):
                if not layer.UpdateExternalReference(str(source),os.path.relpath(source,stage_file.parent)):
                    raise RuntimeError("无法将归档场景的模型引用改为相对路径")
            layer.Save()
        ctx = omni.usd.get_context()
        if not ctx.open_stage(str(stage_file)):
            raise RuntimeError("无法打开整机与柜体组合场景")
        for _ in range(8):
            app.update()
        self.stage = stage = ctx.get_stage()
        self.root = root = stage.GetPrimAtPath(self.robot_path)
        base = root.GetChild("Geometry").GetChild("base_link")
        self.cabinet = module.Cabinet(stage, package=package, root="/D3")
        self.sim.setup_simulation(dt=1/PHYSICS_HZ)
        self.sim.enable_gpu_dynamics(False)
        self.sim.enable_fabric(False)
        for _ in range(5):
            app.update()
        if rgb:
            from .d3_camera import RobotCameras
            self.rig = RobotCameras(stage, root)
        clock.play(commit=True)
        app.update()
        physics = self.sim.get_physics_sim_view()
        self.arm = physics.create_articulation_view(str(base.GetPath()))
        if self.arm.count != 1 or self.arm.max_dofs != 49:
            raise RuntimeError("该场景需要一台 49 自由度 H012 整机")
        self.cabinet.connect()
        self.index = self.cabinet.indices["Item026"]
        self.rotor_index = list(self.cabinet.view.shared_metatype.link_names).index("Item026")
        self.links = {n:i for i,n in enumerate(self.arm.shared_metatype.link_names)}
        names = list(self.arm.shared_metatype.dof_names)
        self.joints = [names.index(n) for n in JOINTS]
        self.gripper = names.index("right_gripper_joint")
        home = dict(zip(root.GetAttribute("routeManager:homeJointNames").Get(),
                        root.GetAttribute("routeManager:homeJointPositions").Get(), strict=True))
        self.home = np.array([[home[n] for n in names]], np.float32)
        # 实际升降轴沿 -Z 定义，-0.30 m 为升高 300 mm。用原有机位看到旋钮和铭牌。
        self.home[0, names.index("lift_joint")] = -.30
        self.home[0, names.index("chest_camera_pitch_joint")] = .11
        self.targets = self.home.copy()
        self.pad_contacts = np.zeros(2)
        self.forbidden = set()
        self.sub = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(self._on_contact)
        self.arm.set_dof_positions(self.home, self.ids)
        self.arm.set_dof_velocities(self.home*0, self.ids)
        self.command(self.home[0, self.joints], self.grip_size[1])
        self.sim.step(steps=180)
        self._bind_tcp()
        rotor_m = self.rotor_pose()
        self.axis = rotor_m[:3, 0]
        # 两侧指垫夹住把手的窄面。最前端指垫落在把手碰撞体内侧，保留柜面净空。
        point = rotor_m[:3,:3] @ self.grip_center + rotor_m[:3,3]
        self.point = point - self.axis * (.25*self.grip_size[0])
        close_axis = rotor_m[:3, 1]
        if close_axis @ self.kin.reference_rotation[:, 0] < 0:
            close_axis = -close_axis
        self.rotation = np.column_stack([close_axis, np.cross(-self.axis, close_axis), -self.axis])
        # 从整机实测链求得的肘部构型启动 IK，避免默认展姿的肘关节奇异点。
        self.pre = self.kin.inverse(self.point + .065*self.axis, self.rotation,
                                    np.array([.064, 1.267, 2.033, .065, -1.729, -.810]))
        clock.pause(commit=True)

    def _on_contact(self, headers, records):
        from pxr import PhysicsSchemaTools
        for h in headers:
            if not h.num_contact_data:
                continue
            a,b = [str(PhysicsSchemaTools.intToSdfPath(i)) for i in (h.actor0,h.actor1)]
            if b.startswith(self.robot_path + "/"):
                a,b = b,a
            if not a.startswith(self.robot_path + "/") or not b.startswith("/D3/"):
                continue
            strength = max(np.linalg.norm(records[i].impulse)
                           for i in range(h.contact_data_offset, h.contact_data_offset+h.num_contact_data))
            if strength <= 1e-8:
                continue
            name = a.rsplit("/",1)[-1]
            if name in self.pads and b == self.handle:
                idx = self.pads.index(name)
                self.pad_contacts[idx] = max(self.pad_contacts[idx], strength)
            else:
                self.forbidden.add((name, b))

    def _bind_tcp(self):
        poses = self.arm.get_link_transforms()[0]
        self.kin.bind_joints(self.arm, self.q())
        self.wrist_link = self.links["right_gripper_link"]
        wrist = transform(poses[self.wrist_link])
        distal = []
        self.pad_tips = {}
        for name in self.pads:
            mat = transform(poses[self.links[name]])
            cloud = self.pad_vertices[name] @ mat[:3,:3].T + mat[:3,3]
            depth = cloud @ wrist[:3,2]
            centre = cloud[depth >= depth.max()-.0005].mean(axis=0)
            distal.append(centre)
            self.pad_tips[name] = mat[:3,:3].T @ (centre - mat[:3,3])
        self.kin.tip = np.mean(distal,axis=0)
        self.kin.reference_rotation = wrist[:3,:3]
        self.tcp_local = wrist[:3,:3].T @ (self.kin.tip - wrist[:3,3])

    def rotor_pose(self):
        return transform(self.cabinet.view.get_link_transforms()[0, self.rotor_index])

    def q(self):
        return self.arm.get_dof_positions()[0, self.joints].copy()

    def gap(self):
        q = self.arm.get_dof_positions()[0,self.gripper]
        m = self.model
        return float(m["c_m"]+m["a_m"]*math.cos(q)+m["b_m"]*math.sin(q))

    def angle(self):
        return math.degrees(self.cabinet.view.get_dof_positions()[0,self.index])

    def command(self, joints, width):
        m = self.model
        if not 0 <= width <= m["opening_max_m"]:
            raise ValueError("夹爪开口超出整机模型的物理行程")
        self.targets[0,self.gripper] = math.asin((width-m["c_m"])/m["radius_m"])+m["phase_rad"]
        self.targets[0,self.joints] = joints
        self.arm.set_dof_position_targets(self.targets,self.ids)

    def observe(self):
        links = self.arm.get_link_transforms()[0]
        wrist = transform(links[self.wrist_link])
        tips = []
        for name in self.pads:
            m = transform(links[self.links[name]])
            tips.append(m[:3,:3] @ self.pad_tips[name] + m[:3,3])
        return dict(q=self.q(), width=self.gap(), angle=self.angle(),
                    tcp=wrist[:3,:3]@self.tcp_local+wrist[:3,3],
                    clearance_m=min(float((p-self.point)@self.axis) for p in tips),
                    pad=self.pad_contacts.copy(), forbidden=sorted(self.forbidden))

    def lamp(self):
        import omni.physx
        step = self.sim.get_simulation_time()
        omni.physx.get_physx_interface().update_transformations(False,True,True,False)
        self.app.update()
        if step != self.sim.get_simulation_time():
            raise RuntimeError("读取灯反馈时发生额外物理步")
        return self.read_lamp_material()

    def read_lamp_material(self):
        from pxr import UsdShade
        number, = self.op["lamp_states"]
        unit = self.cabinet.root.AppendPath(self.cabinet.optics[number])
        core = self.stage.GetPrimAtPath(unit.AppendChild("CoreCylinder"))
        bound = UsdShade.MaterialBindingAPI(core).ComputeBoundMaterial()[0].GetPrim()
        if bound.GetName() in ("CylinderOn","CylinderOff"):
            return bound.GetName()=="CylinderOn"
        attr = bound.GetChild("Texture").GetAttribute("inputs:scale")
        if not attr or attr.Get() is None:
            raise RuntimeError("D3 指示灯材质缺少可读发光输入")
        return any(v>0 for v in list(attr.Get())[:3])

    def step(self):
        self.pad_contacts.fill(0)
        self.forbidden.clear()
        self.sim.step(steps=1)
        self.effect_ns = time.perf_counter_ns()
        # 时间线暂停手动步进时复用交付包的越档判据。档位驱动只能在外力已越过中点后吸合。
        c = self.cabinet
        old = c.state["Item026"]
        new = c._detent(self.op,self.angle(),old)
        if new != old:
            c.set_state("Item026",new)
            c.state["Item026"] = new
        return self.observe()

    def close(self):
        self.sub = None
        if self.rig:
            self.rig.close()
