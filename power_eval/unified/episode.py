"""原动力柜回合。事件由物理子步产生，外部查询只读已经完成的快照。"""

import json
import re
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from power_eval.factory.cabinet import CabinetState
from power_eval.factory.indicator import PRESSED_MM, RELEASED_MM
from power_eval.factory.scene import GOALS
from power_eval.protocol import atomic_json

from .contract import CABINET_TYPE, reset_plan, stamp
from .frames import as_pose, matrix


def phys_pose(values):
    if not np.isfinite(values).all():
        raise RuntimeError("物理位姿包含非有限值")
    q = values[3:].astype(float)
    magnitude = np.linalg.norm(q)
    if abs(magnitude - 1.0) > 1.0e-4:
        raise RuntimeError("物理反馈四元数无效")
    return {
        "position": values[:3].astype(float).tolist(),
        "orientation": (q / magnitude).tolist(),
    }


def new_state(pressed, lit):
    return {"pressed": bool(pressed), "lit": bool(lit)}


class Episode:
    def __init__(self, w, layout, paths, grid, out):
        from pxr import Usd, UsdGeom, UsdPhysics

        self.w, self.grid, self.out = w, grid, out
        self.layout = layout
        cache = UsdGeom.XformCache()
        self.cabinet_matrices = {
            key: np.asarray(
                cache.GetLocalToWorldTransform(w.stage.GetPrimAtPath(path))
            ).T.copy()
            for key, path in paths.items()
        }
        self.poses = {key: as_pose(m) for key, m in self.cabinet_matrices.items()}
        types = {d["id"]: d["type"] for d in layout["devices"]}
        self.devices = {
            key: CabinetState(
                w.stage,
                w.sim.get_physics_sim_view(),
                w.sim.get_simulation_time,
                w.pose,
                path,
            )
            for key, path in paths.items()
            if types[key] == CABINET_TYPE
        }
        self.rest = {}
        self.geometry = {}
        self.home = w.targets.copy()
        self.safety, self.error = "NORMAL", ""
        self.home_base = w.arm.get_root_transforms()[0].copy()
        self.events, self.states = [], {}
        for key, a in self.devices.items():
            w.allowed_buttons.add(a.button["moving"])
            self.rest[key] = {
                p: v.get_transforms().copy()
                for p, v in a.views.items()
                if p in {c["moving"] for c in a.controls.values()}
            }
            self.geometry[key] = {
                "button_face_local_m": a.face_local.tolist(),
                "axis_local": a.button["axis"].tolist(),
                "button_rest_map_pose": phys_pose(
                    a.views[a.button["moving"]].get_transforms()[0]
                ),
                "components": {},
            }
            for name, c in a.controls.items():
                body = a.views[c["moving"]].get_transforms()[0]
                local = np.linalg.solve(self.cabinet_matrices[key], matrix(body))
                component = re.sub(r"(Btn|Knob)(\d+)", r"\1_\2", name).lower()
                self.geometry[key]["components"][component] = {
                    "id": key + "/" + component,
                    "local_pose": as_pose(local),
                    "scored": name == "Btn05",
                    "mechanism": "prismatic" if c["linear"] else "revolute",
                    "bounds": [c["lo"], c["hi"]],
                    "unit": "m" if c["linear"] else "deg",
                }
        self.origins = []
        base_inv = np.linalg.inv(matrix(self.home_base))
        indices, local = w.link_boxes
        points = []
        transforms = w.arm.get_link_transforms()[0]
        for idx, shape in zip(indices, local, strict=True):
            obj = base_inv @ matrix(transforms[idx])
            points.extend(shape @ obj[:3, :3].T + obj[:3, 3])
        self.cloud = np.array(points)
        self.footprint = [
            self.cloud.min(axis=0).tolist(),
            self.cloud.max(axis=0).tolist(),
        ]
        deployment=json.loads((out/"scene.json").read_text())
        self.d3 = None
        if catalog := deployment.get("interaction_device"):
            from .d3_device import D3Device

            self.d3 = D3Device(w, paths[catalog["id"]], catalog)
            self.d3.verify_mount(self.poses[self.d3.key])
        starts = deployment.get("starts_xy_yaw_deg", [p for _, p in GOALS.values()])
        for x, y, angle in starts:
            p = {
                "position": [x, y, float(self.home_base[2])],
                "orientation": Rotation.from_euler("z", angle, degrees=True)
                .as_quat()
                .tolist(),
            }
            if self.free(p):
                self.origins.append(p)
        if not self.origins:
            raise ValueError("此布置没有无碰撞候选起点")
        self.pad_clouds = {}
        cache = UsdGeom.XformCache()
        for name in sorted(w.pads):
            link = w.stage.GetPrimAtPath(w.arm.link_paths[0][w.links[name]])
            shape = next(
                p
                for p in Usd.PrimRange(link)
                if p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI)
            )
            m = np.asarray(
                cache.GetLocalToWorldTransform(shape)
                * cache.GetLocalToWorldTransform(link).GetInverse()
            ).T
            cloud = (
                np.asarray(UsdGeom.Mesh(shape).GetPointsAttr().Get()) @ m[:3, :3].T
                + m[:3, 3]
            )
            self.pad_clouds[name] = cloud.tolist()

    def free(self, pose):
        pos = np.array(pose["position"])
        quat = tuple(pose["orientation"])
        shape = Rotation.from_quat(quat).apply(self.cloud)
        if (shape[:, 2] + pos[2]).min() < -0.012:
            return False
        try:
            cell = self.grid.cell(pos[:2])
        except ValueError:
            return False
        half = np.max(abs(shape[:, :2]), axis=0)
        # 对不同请求无需缓存整幅图。直接查该起点的运输包络矩形。
        nx, ny = np.ceil((half + 0.02) / self.grid.resolution).astype(int)
        r, c = cell
        return (
            r >= ny
            and c >= nx
            and r + ny < self.grid.occupied.shape[0]
            and c + nx < self.grid.occupied.shape[1]
            and not self.grid.occupied[r - ny : r + ny + 1, c - nx : c + nx + 1].any()
        )

    def physical_ns(self):
        return round(self.w.sim.get_simulation_time() * 1_000_000_000)

    def plan(self, data):
        seed, start, lights = reset_plan(data, self.devices, self.origins)
        if not self.free(start):
            raise ValueError("robot_pose 在边界外或与场景/地面干涉")
        return seed, start, lights

    def reset(self, plan):
        seed, start, lights = plan
        w = self.w
        w.targets = self.home.copy()
        target = np.array([[*start["position"], *start["orientation"]]], np.float32)
        w.arm.set_root_transforms(target, w.ids)
        w.arm.set_root_velocities(np.zeros((1, 6), np.float32), w.ids)
        w.arm.set_dof_positions(w.targets, w.ids)
        zero = np.zeros_like(w.targets)
        w.arm.set_dof_velocities(zero, w.ids)
        w.arm.set_dof_position_targets(w.targets, w.ids)
        w.arm.set_dof_velocity_targets(zero, w.ids)
        for key, a in self.devices.items():
            for p, rest in self.rest[key].items():
                view = a.views[p]
                view.set_transforms(rest, w.ids)
                view.set_velocities(np.zeros((1, 6), np.float32), w.ids)
            lit = lights[key + "/btn_05"]
            a.indicator.set_light(lit)
            a.indicator.armed = True
            a.indicator.events.clear()
            self.states[key] = new_state(False, lit)
        w.environment_contacts.clear()
        w.contact_by_link.clear()
        w.control_contacts.clear()
        if self.d3:
            self.d3.reset()
        w.sim.step(steps=1)
        if self.d3:
            self.d3.update()
            self.d3.verify_mount(self.poses[self.d3.key])
        if w.environment_contacts:
            raise RuntimeError("重置姿态产生了非目标接触")
        for key, a in self.devices.items():
            if (
                abs(a.value("Btn05")) > RELEASED_MM
                or a.indicator.read()["on"] != lights[key + "/btn_05"]
            ):
                raise RuntimeError("重置后物理按钮或发光材质未复位")
        if np.linalg.norm(w.arm.get_root_transforms()[0, :3] - target[0, :3]) > 0.005:
            raise RuntimeError("重置后底盘实际位姿超差")
        self.events.clear()
        self.safety, self.error = "NORMAL", ""
        self.id = "episode_" + uuid.uuid4().hex
        self.audit = self.out / "episodes" / self.id
        self.audit.mkdir(parents=True)
        self.seed = seed
        result = {
            "success": True,
            "error": "",
            "episode_id": self.id,
            "actual_seed": seed,
        }
        atomic_json(
            self.audit / "reset.json",
            {
                "response": result,
                "robot_pose": start,
                "lights": lights,
                "snapshot": self.snapshot(),
            },
        )
        return result

    def stop_motion(self):
        w = self.w
        w.targets = w.arm.get_dof_positions().copy()
        w.arm.set_dof_position_targets(w.targets, w.ids)
        w.arm.set_dof_velocity_targets(np.zeros_like(w.targets), w.ids)

    def step(self):
        w = self.w
        w.control_contacts.clear()
        w.sim.step(steps=1)
        if self.d3:
            self.d3.update()
        if w.environment_contacts and self.safety == "NORMAL":
            self.safety, self.error = (
                "LOCKED",
                f"非目标接触 {sorted(w.environment_contacts)[:2]}",
            )
            self.stop_motion()
        for key, a in self.devices.items():
            before = self.states[key]
            travel = -a.value("Btn05")
            impulse = w.control_contacts.get(a.button["moving"], 0.0)
            if not before["pressed"] and travel >= PRESSED_MM and impulse > 1e-8:
                a.indicator.update(travel, w.sim.get_simulation_time())
                after = new_state(True, a.indicator.read()["on"])
                if after["lit"] == before["lit"]:
                    raise RuntimeError("有效按压后灯态未切换")
                action = "press"
            elif before["pressed"] and travel <= RELEASED_MM:
                a.indicator.update(travel, w.sim.get_simulation_time())
                after = new_state(False, a.indicator.read()["on"])
                action = "release"
            else:
                continue
            if (
                abs(
                    a.button["prim"]
                    .GetAttribute("drive:linear:physics:targetPosition")
                    .Get()
                )
                > 1e-8
            ):
                raise RuntimeError("按钮回位弹簧目标被外部更改")
            event = {
                "seq": len(self.events) + 1,
                "stamp": stamp(self.physical_ns()),
                "object_id": key + "/btn_05",
                "action": action,
                "state_before": before,
                "state_after": after,
            }
            self.events.append(event)
            self.states[key] = after
            with (self.audit / "physical_events.jsonl").open("a") as file:
                file.write(
                    json.dumps(
                        {
                            **event,
                            "stroke_mm": travel,
                            "pad_impulse_Ns": impulse,
                            "spring_target_m": 0.0,
                            "emission": a.indicator.read()["outputs"]["Btn05"],
                        }
                    )
                    + "\n"
                )

    def snapshot(self):
        objects = []
        for key, a in self.devices.items():
            objects.append(
                {"id": key, "parent_id": None, "pose": self.poses[key], "state": {}}
            )
            state = self.states[key]
            if state["lit"] != a.indicator.read()["on"]:
                raise RuntimeError("物理快照灯态与实际发光材质不一致")
            objects.append(
                {
                    "id": key + "/btn_05",
                    "parent_id": key,
                    "pose": phys_pose(a.views[a.button["moving"]].get_transforms()[0]),
                    "state": state,
                }
            )
        for key, device_pose in self.poses.items():
            if key not in self.devices:
                state = {}
                if self.d3 and key == self.d3.key:
                    state = {"asset_version": self.d3.catalog["asset_version"],
                             "sha256": self.d3.catalog["sha256"], "joint_topic": self.d3.catalog["joint_topic"]}
                objects.append(
                    {"id": key, "parent_id": None, "pose": device_pose, "state": state}
                )
        return {
            "episode_id": self.id,
            "stamp": stamp(self.physical_ns()),
            "frame_id": "map",
            "robot_pose": phys_pose(self.w.arm.get_root_transforms()[0]),
            "objects": objects,
            "events": self.events.copy(),
        }
