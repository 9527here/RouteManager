"""已发布 D3 柜的 PhysX 反馈及原资产电气图。只接收机器人与柜体的物理交互。"""

import math

import numpy as np


class D3Device:
    def __init__(self, world, path, catalog):
        import omni.graph.core as og
        from pxr import Usd, UsdPhysics

        self.catalog = catalog
        self.key = catalog["id"]
        self.ids = world.ids
        self.view = world.sim.get_physics_sim_view().create_articulation_view(path)
        by_joint = {op["joint"].split("/")[-1]: op for op in catalog["operators"]}
        if self.view.count != 1 or set(self.view.shared_metatype.dof_names) != set(by_joint):
            raise RuntimeError("D3 PhysX 实际关节与发布的操作清单不一致")
        self.names = list(self.view.shared_metatype.dof_names)
        self.initial = []
        self.drives = []
        self.indices = {name: i for i, name in enumerate(self.view.shared_metatype.link_names)}
        self.body_index = self.indices["Body"]
        root = world.stage.GetPrimAtPath(path)
        for name in self.names:
            op = by_joint[name]
            value = op["positions"][op["default"]]
            joint = world.stage.GetPrimAtPath(root.GetPath().AppendPath(op["joint"]))
            drive = UsdPhysics.DriveAPI.Get(joint, op["mode"])
            self.drives.append((drive.GetTargetPositionAttr(), value))
            self.initial.append(math.radians(value) if op["mode"] == "angular" else value)
            world.allowed_buttons.add(str(root.GetPath().AppendPath(op["body"])))
        self.initial = np.asarray([self.initial], dtype=np.float32)
        # 自锁、急停和漏保的原生图还保存机械位置以外的状态。复位同一回合的所有锁存量。
        self.defaults = [(attr, attr.Get()) for prim in Usd.PrimRange(root) for attr in prim.GetAuthoredAttributes()
                         if attr.GetName().startswith("d3:") and str(attr.GetTypeName()) in ("bool", "float", "double", "int")]
        self.graphs = []
        # 接触评测逐物理步推进，画面可能一直无人订阅。给原生电气图同一物理步的显式时钟，
        # 保留其原有触点、锁存、灯光和供电计算，避免依赖窗口的 OnTick。
        with Usd.EditContext(world.stage, world.stage.GetSessionLayer()):
            for graph_name in ("ControlDetents", "MainACBreakerLogic", "LampFeedback"):
                prim = root.GetChild(graph_name)
                tick_outputs = {
                    node.GetPath().AppendProperty("outputs:tick") for node in prim.GetChildren()
                    if node.GetAttribute("node:type").Get() == "omni.graph.action.OnTick"
                }
                edges = [(str(source), str(attr.GetPath())) for node in prim.GetChildren()
                         for attr in node.GetAttributes() for source in attr.GetConnections()
                         if source in tick_outputs]
                if not edges:
                    raise ValueError(f"{graph_name} 找不到原生时钟的输出连接")
                graph = og.get_graph_by_path(str(prim.GetPath()))
                keys = og.Controller.Keys
                og.Controller.edit(graph, {
                    keys.CREATE_NODES: [("PhysicsUpdate", "omni.graph.action.OnImpulseEvent")],
                    keys.DISCONNECT: edges,
                    keys.CONNECT: [("PhysicsUpdate.outputs:execOut", attr) for attr in dict.fromkeys(target for _, target in edges)],
                })
                fire = og.Controller.attribute(str(prim.GetPath()) + "/PhysicsUpdate.state:enableImpulse")
                self.graphs.append((graph, fire))
        self.last_positions = None
        self.pending_ticks = 0

    def reset(self):
        for attr, value in self.defaults + self.drives:
            if attr.Get() != value:
                attr.Set(value)
        self.view.set_dof_position_targets(self.initial, self.ids)
        self.view.set_dof_positions(self.initial, self.ids)
        self.view.set_dof_velocities(np.zeros_like(self.initial), self.ids)
        self.last_positions = None

    def update(self):
        q = self.view.get_dof_positions()[0]
        if not np.isfinite(q).all():
            raise RuntimeError("D3 关节反馈含非有限数值")
        if self.last_positions is None or np.max(np.abs(q - self.last_positions)) > 1.e-6:
            self.last_positions = q.copy()
            self.pending_ticks = 3
        if self.pending_ticks:
            for graph, fire in self.graphs:
                fire.set(True)
                graph.evaluate()
            self.pending_ticks -= 1

    def verify_mount(self, pose):
        body = self.view.get_link_transforms()[0, self.body_index]
        if (np.linalg.norm(body[:3] - pose["position"]) > 0.005
                or abs(np.dot(body[3:], pose["orientation"])) < 0.9999):
            raise RuntimeError(f"D3 实际基座偏离布置位姿：{body.tolist()}")

    def publish_joints(self, publisher, stamp):
        from sensor_msgs.msg import JointState

        if publisher.get_subscription_count():
            msg = JointState()
            msg.header.stamp = stamp
            msg.name = self.names
            msg.position = self.view.get_dof_positions()[0].astype(float).tolist()
            msg.velocity = self.view.get_dof_velocities()[0].astype(float).tolist()
            publisher.publish(msg)
