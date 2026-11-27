"""原动力柜：按真实关节两侧刚体的相对位姿读数，保留自复位按钮的过程证据。"""

import math

import numpy as np
from scipy.spatial.transform import Rotation

from power_eval.protocol import atomic_json

from .indicator import PRESSED_MM, Indicator
from .scene import CABINET_PRIM


class CabinetState:
    def __init__(self, stage, physics, clock, base_pose, cabinet=CABINET_PRIM):
        from pxr import Usd, UsdGeom, UsdPhysics

        self.stage, self.clock, self.base_pose = stage, clock, base_pose
        self.indicator = Indicator(stage, cabinet) if stage.GetPrimAtPath(cabinet + "/EvaluationSignal") else None
        self.controls = {}
        self.views = {}
        root = stage.GetPrimAtPath(cabinet)
        for prim in Usd.PrimRange(root):
            if not prim.IsA(UsdPhysics.Joint):
                continue
            joint = UsdPhysics.Joint(prim)
            linear = prim.IsA(UsdPhysics.PrismaticJoint)
            name = prim.GetName().removesuffix("_Joint")
            a = str(joint.GetBody0Rel().GetTargets()[0])
            b = str(joint.GetBody1Rel().GetTargets()[0])
            for path in (a, b):
                if path not in self.views:
                    view = physics.create_rigid_body_view(path)
                    if view.count != 1:
                        raise RuntimeError("未读到柜体物理刚体 " + path)
                    self.views[path] = view
            axis = np.eye(3)["XYZ".index(prim.GetAttribute("physics:axis").Get())]
            frame = joint.GetLocalRot0Attr().Get()
            axis = Rotation.from_quat([*frame.GetImaginary(), frame.GetReal()]).apply(axis)
            self.controls[name] = {
                "anchor": a,
                "moving": b,
                "axis": axis,
                "linear": linear,
                "prim": prim,
                "lo": float(prim.GetAttribute("physics:lowerLimit").Get()),
                "hi": float(prim.GetAttribute("physics:upperLimit").Get()),
            }
        if "Btn05" not in self.controls or len(self.controls) != 11:
            raise RuntimeError("动力柜关节集合不匹配")
        self.button = self.controls["Btn05"]
        mv = stage.GetPrimAtPath(self.button["moving"])
        cache = UsdGeom.XformCache()
        inv = cache.GetLocalToWorldTransform(mv).GetInverse()
        p = next(
            p for p in Usd.PrimRange(mv) if p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI)
        )
        vertices = np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
        m = np.asarray(cache.GetLocalToWorldTransform(p) * inv)
        local = (np.c_[vertices, np.ones(len(vertices))] @ m)[:, :3]
        front = local[local[:, 0] > local[:, 0].max() - 0.0001]
        self.face_local = front.mean(axis=0)
        self.face_local[0] = local[:, 0].max()

    def pose(self, path):
        values = self.views[path].get_transforms()[0]
        if not np.isfinite(values).all():
            raise RuntimeError("柜体位姿非有限数 " + path)
        return values[:3].astype(float), Rotation.from_quat(values[3:])

    def value(self, key):
        item = self.controls[key]
        p0, r0 = self.pose(item["anchor"])
        p1, r1 = self.pose(item["moving"])
        if item["linear"]:
            return 1000 * float(r0.inv().apply(p1 - p0) @ item["axis"])
        return math.degrees(float((r0.inv() * r1).as_rotvec() @ item["axis"]))

    def face(self):
        p, r = self.pose(self.button["moving"])
        _, anchor = self.pose(self.button["anchor"])
        return p + r.apply(self.face_local), anchor.apply(self.button["axis"])

    def snapshot(self):
        result = {}
        for key, c in self.controls.items():
            value = self.value(key)
            if c["linear"]:
                state = "压入" if value <= -3 else "复位" if abs(value) <= 0.5 else "中间行程"
            else:
                state = "零位" if abs(value) < 1 else "正转" if value > 0 else "反转"
            result[key] = {"value": value, "unit": "mm" if c["linear"] else "deg", "state": state}
        from pxr import Usd, UsdGeom, UsdShade

        indicator = self.indicator.read() if self.indicator else None
        lamps = {}
        for name in sorted({"Btn01","Btn02","Btn03"} | set(self.indicator.targets if self.indicator else ())):
            body = self.stage.GetPrimAtPath(self.controls[name]["moving"])
            mesh = next(p for p in Usd.PrimRange(body) if p.IsA(UsdGeom.Mesh))
            mat = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()[0]
            surface = mat.ComputeSurfaceSource()[0]
            emission = surface.GetInput("emissiveColor") if surface else None
            value = emission.Get() if emission else None
            # 原柜没有电气状态机，不能从红/绿底色反推带电或合闸状态。
            lamps[name] = {
                "bound_material": str(mat.GetPath()),
                "shader": str(surface.GetIdAttr().Get()) if surface else None,
                "emissive_color": list(value) if value is not None else None,
                "electrical_state": None,
                "simulated_on": indicator["on"] if indicator and name in indicator["outputs"] else None,
            }
        return {
            "source": "PhysX rigid-body transforms in joint frame",
            "sim_time_s": self.clock(),
            "base_xy_yaw_rad": self.base_pose().tolist(),
            "controls": result,
            "lamp_appearance": lamps,
            "indicator": indicator,
        }


class FingerTip:
    def __init__(self, w):
        from pxr import Usd, UsdGeom, UsdPhysics

        self.w = w
        wrist = w.arm.get_link_transforms()[0, w.links["right_gripper_link"]]
        rot = Rotation.from_quat(wrist[3:])
        z = rot.as_matrix()[:, 2]
        cache = UsdGeom.XformCache()
        tips = []
        for name in sorted(w.pads):
            path = w.arm.link_paths[0][w.links[name]]
            p = w.stage.GetPrimAtPath(path)
            mesh = next(
                child
                for child in Usd.PrimRange(p)
                if child.HasAPI(UsdPhysics.CollisionAPI) and child.IsA(UsdGeom.Mesh)
            )
            m = np.asarray(
                cache.GetLocalToWorldTransform(mesh) * cache.GetLocalToWorldTransform(p).GetInverse()
            )
            vertices = np.asarray(UsdGeom.Mesh(mesh).GetPointsAttr().Get())
            local = (np.c_[vertices, np.ones(len(vertices))] @ m)[:, :3]
            body = w.arm.get_link_transforms()[0, w.links[name]]
            cloud = Rotation.from_quat(body[3:]).apply(local) + body[:3]
            depth = cloud @ z
            tips.append(cloud[depth >= depth.max() - 0.0004].mean(axis=0))
        self.tip_local = rot.inv().apply(np.mean(tips, axis=0) - wrist[:3])
        self.bind()

    def live(self):
        wrist = self.w.arm.get_link_transforms()[0, self.w.links["right_gripper_link"]]
        rot = Rotation.from_quat(wrist[3:])
        return wrist[:3] + rot.apply(self.tip_local), rot.as_matrix()

    def bind(self):
        self.w.kin.bind_joints(self.w.arm, self.w.q())
        self.w.kin.tip, self.w.kin.reference_rotation = self.live()


def operate(w, asset, policy, out, views):
    import json

    name = "Btn05"
    face, axis = asset.face()
    drive = asset.button["prim"].GetAttribute("drive:linear:physics:targetPosition")
    if abs(drive.Get()) > 1e-8 or abs(asset.value(name)) > 0.5:
        raise ValueError("Btn05 初态不在回位点")
    w.allowed_control = asset.button["moving"]
    start_base = w.pose()
    steps = 0
    peak = peak_force = qualified = 0.0
    evidence = []
    pressed = None
    if asset.indicator is None:
        raise RuntimeError("请打开带物理按钮联动的工厂入口")
    if asset.indicator.read()["on"]:
        raise ValueError("回合开始时指示灯已亮")

    def step():
        nonlocal steps, peak, peak_force, qualified, pressed
        w.control_contacts.clear()
        w.sim.step(steps=1)
        w.ensure_clear()
        steps += 1
        travel = -asset.value(name)
        force = w.control_contacts.get(w.allowed_control, 0.0)
        asset.indicator.update(travel, w.sim.get_simulation_time())
        peak = max(peak, travel)
        peak_force = max(peak_force, force)
        if force > 1e-8:
            qualified = max(qualified, travel)
        if force > 1e-8 and travel >= 4.5 and pressed is None:
            pressed = asset.snapshot()
        if steps % 8 == 0 or force > 1e-8:
            evidence.append([w.sim.get_simulation_time(), travel, force])
        if abs(drive.Get()) > 1e-8:
            raise RuntimeError("动作期间按钮驱动偏离弹簧回位点")
        if (out / "STOP").exists():
            raise InterruptedError("用户停止工厂评测")

    def move(q, seconds):
        start = w.q()
        count = max(1, round(seconds * 60))
        for i in range(1, count + 1):
            u = i / count
            u = u * u * u * (10 + u * (-15 + 6 * u))
            w.command_arm(start + (q - start) * u)
            for _ in range(4):
                step()

    if policy == "hold":
        for _ in range(240):
            step()
        if qualified >= 4.5 or peak_force > 1e-8 or peak > 0.5:
            raise RuntimeError("静止负对照出现意外接触或运动")
        return {
            "success": False,
            "reason": "静止对照未产生有效按压",
            "peak_travel_mm": peak,
            "loaded_travel_mm": qualified,
            "peak_pad_impulse_Ns": peak_force,
            "residual_mm": abs(asset.value(name)),
            "expected_negative": True,
        }
    lift = w.names.index("lift_joint")
    grip = w.names.index("right_gripper_joint")
    model = json.loads(w.root.GetAttribute("routeManager:gripperStrokeModelJson").Get())
    closed = math.asin((0.0015 - model["c_m"]) / model["radius_m"]) + model["phase_rad"]
    l0, g0 = w.targets[0, [lift, grip]]
    for i in range(120):
        u = min(1.0, (i + 1) / 95)
        u = u * u * (3.0 - 2.0 * u)
        w.targets[0, lift] = l0 + u * (-0.08 - l0)
        w.targets[0, grip] = g0 + u * (closed - g0)
        w.arm.set_dof_position_targets(w.targets, w.ids)
        for _ in range(4):
            step()
    tip = FingerTip(w)
    # 指尖沿面板法向压入，腕部横轴选择最接近当前姿态的一支。
    side = np.array([0.0, 1.0, 0.0])
    if side @ w.kin.reference_rotation[:, 0] < 0:
        side = -side
    orientation = np.column_stack((side, np.cross(-axis, side), -axis))
    seeds = [
        np.array([0.1, 1.28, 1.95, 0.1, -1.65, -0.85]),
        w.q(),
        np.array([0.2, 1.4, 1.3, -1.4, -1.5, -1.14]),
    ]
    for seed in seeds:
        try:
            q = w.kin.inverse(face + 0.075 * axis, orientation, seed)
            break
        except ValueError:
            continue
    else:
        raise RuntimeError("当前驻车实测位置无法得到柜面预按压 IK")
    print("按钮预接近", q.tolist(), flush=True)
    move(q, 6.0)
    for _ in range(100):
        step()
    cycles = []
    for cycle, expected in ((1, True), (2, False)):
        pressed = None
        peak = peak_force = qualified = 0.0
        tip.bind()
        # 每次从实测回撤位沿面板法向再次进给。保持开关的翻转只由按钮实际行程触发。
        for gap in (0.035, 0.012, 0.003, -0.002, -0.005, -0.008):
            q = w.kin.inverse(face + gap * axis, orientation, w.q())
            move(q, 0.45)
            for _ in range(24):
                step()
            if qualified >= PRESSED_MM:
                break
        if views:
            views.save(w, "Control", out / ("contact.png" if cycle == 1 else "contact_second.png"))
        if pressed:
            atomic_json(out / ("pressed.json" if cycle == 1 else "pressed_second.json"), pressed)
        tip.bind()
        q = w.kin.inverse(face + 0.065 * axis, orientation, w.q())
        move(q, 0.85)
        for _ in range(120):
            step()
        residual = abs(asset.value(name))
        clearance = float((tip.live()[0] - asset.face()[0]) @ axis)
        parked = float(np.linalg.norm(w.pose()[:2] - start_base[:2]))
        released = asset.snapshot()
        if cycle == 1:
            atomic_json(out / "after_first.json", released)
            if views:
                views.save(w, "Control", out / "after_first.png")
        success = bool(
            pressed
            and qualified >= PRESSED_MM
            and residual <= 0.5
            and clearance >= 0.012
            and parked <= 0.025
            and pressed["indicator"]["on"] == expected
            and released["indicator"]["on"] == expected
            and len(asset.indicator.events) == cycle
        )
        cycles.append(
            {
                "cycle": cycle,
                "success": success,
                "peak_travel_mm": peak,
                "loaded_travel_mm": qualified,
                "peak_pad_impulse_Ns": peak_force,
                "residual_mm": residual,
                "retreat_mm": 1000 * clearance,
                "base_motion_m": parked,
                "lamp_after_release": released["indicator"],
            }
        )
        print("按压、释放与灯状态", cycles[-1], flush=True)
        if not success:
            break
    atomic_json(
        out / "press_trace.json",
        {"columns": ["sim_time_s", "press_mm", "pad_impulse_Ns"], "samples": evidence},
    )
    last = cycles[-1]
    return {
        **last,
        "success": len(cycles) == 2 and all(c["success"] for c in cycles),
        "control": name,
        "cycles": cycles,
        "indicator_events": asset.indicator.events,
        "measured_contact_impulses_Ns": w.contact_by_link,
        "physics_steps": steps,
    }
