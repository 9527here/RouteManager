"""Humble 设备接口。接收线程只校验消息和记录到达时刻，主线程独占物理。"""

import math
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory

from .contract import GROUPS, RIGHT, WHEELS, stamp, trajectory, vector

CMD = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
FEEDBACK = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
STATIC = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class Bridge:
    def __init__(self, world, timeouts):
        self.world = world
        self.timeouts = timeouts
        self.indices = {n: i for i, n in enumerate(world.names)}
        self.bounds = dict(zip(world.names, world.arm.get_dof_limits()[0], strict=True))
        self.speeds = dict(
            zip(world.names, world.arm.get_dof_max_velocities()[0], strict=True)
        )
        self.grip = world.grip_model
        self.lock = threading.Lock()
        self.pending, self.last, self.errors = {}, {}, {}
        self.cutoff = {}
        self.accepting = False
        self.rolling = False
        self.epoch_ns = self.now_ns = 0
        self.counts = dict.fromkeys(GROUPS, 0)
        rclpy.init(args=[])
        self.node = rclpy.create_node("h012_unified_sim")
        self.clock = self.node.create_publisher(Clock, "/clock", FEEDBACK)
        self.joints = self.node.create_publisher(JointState, "/joint_states", FEEDBACK)
        self.tf = self.node.create_publisher(TFMessage, "/tf", FEEDBACK)
        self.static = self.node.create_publisher(TFMessage, "/tf_static", STATIC)
        for group in ("chassis", "lift", "head"):
            self.node.create_subscription(
                JointTrajectory,
                f"/robot/sim/{group}/command",
                lambda m, g=group: self.receive(g, m),
                CMD,
            )
        for group, leaf in (("arm", "joint_states"), ("gripper", "gripper")):
            self.node.create_subscription(
                JointState,
                "/rm65_robot/sim/right_arm/control/" + leaf,
                lambda m, g=group: self.receive(g, m),
                CMD,
            )
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def receive(self, group, msg):
        received = time.monotonic()
        with self.lock:
            if not self.accepting:
                return
            try:
                ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                if ns < self.epoch_ns or ns < self.cutoff.get(group, 0):
                    return
                if (
                    ns > self.now_ns
                    or not 0 <= msg.header.stamp.nanosec < 1_000_000_000
                ):
                    raise ValueError("指令时间戳不在本轮仿真时间内")
                if group in ("chassis", "lift", "head"):
                    target, vel = trajectory(group, msg, self.bounds, self.speeds)
                elif group == "arm":
                    names = list(msg.name)
                    if (
                        not names
                        or len(set(names)) != len(names)
                        or set(names) - set(RIGHT)
                    ):
                        raise ValueError("右臂关节名非法")
                    target = dict(
                        zip(names, vector(list(msg.position), len(names)), strict=True)
                    )
                    if any(
                        not self.bounds[n][0] <= v <= self.bounds[n][1]
                        for n, v in target.items()
                    ):
                        raise ValueError("右臂目标越限")
                    vel = {}
                else:
                    (width,) = vector(list(msg.position), 1)
                    if (
                        list(msg.name) != ["gripper"]
                        or not 0 <= width <= self.grip["opening_max_m"]
                    ):
                        raise ValueError("夹爪需使用 gripper 和合法米制开口")
                    q = (
                        math.asin((width - self.grip["c_m"]) / self.grip["radius_m"])
                        + self.grip["phase_rad"]
                    )
                    target, vel = (
                        {
                            "right_gripper_joint": max(
                                0.0, min(q, self.grip["q_max_rad"])
                            )
                        },
                        {},
                    )
                positions, velocities = self.pending.setdefault(group, ({}, {}))
                positions.update(target)
                velocities.update(vel)
                self.last[group] = received
                self.cutoff[group] = ns
                self.counts[group] += 1
                self.errors.pop(group, None)
            except (ValueError, TypeError, OverflowError) as exc:
                self.errors[group] = f"{group}: {exc}"

    def fence(self, ns, enabled):
        with self.lock:
            self.pending.clear()
            self.rolling = False
            self.last.clear()
            self.cutoff.clear()
            self.errors.clear()
            self.counts = dict.fromkeys(GROUPS, 0)
            self.epoch_ns = self.now_ns = ns
            self.accepting = enabled

    def apply(self):
        w = self.world
        with self.lock:
            pending, self.pending = self.pending, {}
            expired = [
                g
                for g, t in self.last.items()
                if time.monotonic() - t > self.timeouts[g]
            ]
            for group in expired:
                self.last.pop(group)
                pending.pop(group, None)
                self.cutoff[group] = self.now_ns
            error = " | ".join(self.errors.values())
        positions, velocities = {}, {}
        for p, v in pending.values():
            positions.update(p)
            velocities.update(v)
        if expired:
            q = w.arm.get_dof_positions()[0]
            for group in expired:
                if group == "chassis":
                    velocities.update(dict.fromkeys(WHEELS, 0.0))
                else:
                    positions.update(
                        {n: float(q[self.indices[n]]) for n in GROUPS[group]}
                    )
        # 底盘在此模式只有这一处写目标；沿用 R4 的运输收臂互锁。
        if velocities:
            self.rolling = any(abs(v) > 1.0e-8 for v in velocities.values())
        if self.rolling:
            q = w.arm.get_dof_positions()[0]
            if any(
                abs(float(q[i]) - home) > 0.08
                or abs(positions.get(w.names[i], float(w.targets[0, i])) - home) > 0.08
                for i, home in w.transport.items()
            ):
                velocities = dict.fromkeys(WHEELS, 0.0)
                self.rolling = False
                error = "底盘已停车，运输时双臂需要收回"
        if positions:
            for n, v in positions.items():
                w.targets[0, self.indices[n]] = v
            w.arm.set_dof_position_targets(w.targets, w.ids)
        if velocities:
            speed = w.arm.get_dof_velocity_targets().copy()
            for n, v in velocities.items():
                speed[0, self.indices[n]] = v
            w.arm.set_dof_velocity_targets(speed, w.ids)
        return error

    def publish_clock(self, ns):
        with self.lock:
            self.now_ns = ns
        t = Time(**stamp(ns))
        self.clock.publish(Clock(clock=t))
        return t

    def joint_feedback(self, t):
        w = self.world
        out = JointState()
        out.header.stamp = t
        out.name = w.names
        q, v = w.arm.get_dof_positions()[0], w.arm.get_dof_velocities()[0]
        if not np.isfinite(q).all() or not np.isfinite(v).all():
            raise RuntimeError("关节反馈非有限")
        out.position, out.velocity = q.astype(float).tolist(), v.astype(float).tolist()
        self.joints.publish(out)

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
        rclpy.shutdown()
