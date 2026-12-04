"""独立 Humble 客户端。用真实话题发手臂目标，仅通过 HTTP 初始化、读取评分证据。"""

import argparse
import json
import os
import threading
import time
from collections import OrderedDict
from pathlib import Path
from urllib.parse import urlencode
from urllib.request import Request, urlopen

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from power_eval.kinematics import PadKinematics
from power_eval.protocol import atomic_json

from .contract import MAX_SEED, RIGHT
from .frames import matrix
from .press_motion import PressPathToleranceError, press_curve
from .ros import CMD, FEEDBACK, STATIC


def ns(t):
    return t.sec * 10**9 + t.nanosec


def transform_data(ts):
    p, q = ts.transform.translation, ts.transform.rotation
    return ts.header.frame_id, matrix([p.x, p.y, p.z, q.x, q.y, q.z, q.w])


class Client:
    def __init__(self, desc, url, out, cabinet_id, stop_file=None, continuous=False):
        self.desc, self.url, self.out = desc, url, out
        self.id = cabinet_id
        self.stop_file = stop_file
        self.continuous = continuous
        self.motion_samples = []
        self.phase = ""
        self.last_motion_stamp = None
        self.viewer = desc.get("viewer") if stop_file else None
        self.next_identity_check = 0.0
        self.button = self.id + "/btn_05"
        self.requests = []
        self.counts = dict.fromkeys(("lift", "gripper", "arm"), 0)
        self.node = rclpy.create_node("external_btn05_acceptance")
        self.lock = threading.Lock()
        self.joints, self.dynamic, self.fixed = OrderedDict(), OrderedDict(), {}
        self.node.create_subscription(
            JointState, "/joint_states", self.on_joints, FEEDBACK
        )
        self.node.create_subscription(TFMessage, "/tf", self.on_tf, FEEDBACK)
        self.node.create_subscription(TFMessage, "/tf_static", self.on_static, STATIC)
        self.lift = self.node.create_publisher(
            JointTrajectory, "/robot/sim/lift/command", CMD
        )
        self.arm = self.node.create_publisher(
            JointState, "/rm65_robot/sim/right_arm/control/joint_states", CMD
        )
        self.grip = self.node.create_publisher(
            JointState, "/rm65_robot/sim/right_arm/control/gripper", CMD
        )
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.latest_q = None

    def on_joints(self, m):
        with self.lock:
            self.joints[ns(m.header.stamp)] = (
                m.header.stamp,
                dict(zip(m.name, m.position)),
            )
            if len(self.joints) > 80:
                self.joints.popitem(last=False)

    def on_tf(self, m):
        if not m.transforms:
            return
        with self.lock:
            self.dynamic[ns(m.transforms[0].header.stamp)] = {
                t.child_frame_id: transform_data(t) for t in m.transforms
            }
            if len(self.dynamic) > 100:
                self.dynamic.popitem(last=False)

    def on_static(self, m):
        with self.lock:
            self.fixed.update(
                {t.child_frame_id: transform_data(t) for t in m.transforms}
            )

    def frame(self):
        with self.lock:
            common = self.joints.keys() & self.dynamic.keys()
            if not common or not self.fixed:
                return None
            key = max(common)
            t, q = self.joints[key]
            edges = {**self.fixed, **self.dynamic[key]}
        matrices = {"map": np.eye(4)}

        def resolve(n):
            if n not in matrices:
                parent, local = edges[n]
                matrices[n] = resolve(parent) @ local
            return matrices[n]

        for n in edges:
            resolve(n)
        return t, q, matrices

    def check_stop(self):
        if self.stop_file and self.stop_file.is_file():
            raise InterruptedError("已按要求停发演示指令")
        if self.viewer and time.monotonic() >= self.next_identity_check:
            # 窗口退出后，同一端口和域可供下次使用。旧客户端须在外部停止下发。
            with urlopen(self.url + "/viewer/session", timeout=2) as response:
                if json.load(response) != self.viewer:
                    raise InterruptedError("原来的 Isaac 窗口已关闭")
            self.next_identity_check = time.monotonic() + 0.5

    def progress(self, phase):
        self.phase = phase
        if self.stop_file:
            atomic_json(self.out / "progress.json", {"phase": phase})

    def request(self, path, body=None, label=None):
        self.check_stop()
        request = Request(
            self.url + path,
            data=None if body is None else json.dumps(body).encode(),
            headers={"Content-Type": "application/json"},
        )
        with urlopen(request, timeout=150) as resp:
            value = json.load(resp)
            self.requests.append(
                {
                    "label": label,
                    "method": request.get_method(),
                    "path": path,
                    "request": body,
                    "http": resp.status,
                    "response": value,
                }
            )
        atomic_json(self.out / "http_transcript.json", self.requests)
        return value

    def truth(self, label):
        doc = self.request(
            "/sim/ground_truth?" + urlencode({"object_ids": self.id}), label=label
        )
        if doc["episode_id"] != self.episode:
            raise RuntimeError("采样时轮次已被替换")
        atomic_json(self.out / (label + ".json"), doc)
        return doc

    def state(self, snapshot):
        return next(
            obj["state"] for obj in snapshot["objects"] if obj["id"] == self.button
        )

    def wait_for_release(self, cycle, expected_light):
        # 指尖已撤开后停止发送新目标，按按钮自身弹簧的实测回弹记松手。
        label = f"cycle{cycle}_release_check"
        start = ns(self.frame()[0])
        next_check = start
        stall_deadline = time.monotonic() + 100.0
        while time.monotonic() < stall_deadline:
            self.check_stop()
            current = ns(self.frame()[0])
            if current >= next_check:
                snapshot = self.truth(label)
                if self.state(snapshot) != {"pressed": True, "lit": expected_light}:
                    return snapshot
                if current - start >= 8_000_000_000:
                    raise TimeoutError(f"第 {cycle} 次撤回后按钮仍未物理复位")
                next_check = current + 200_000_000
                stall_deadline = time.monotonic() + 100.0
            time.sleep(0.05)
        raise TimeoutError("等待按钮回弹时仿真反馈已停滞")

    def send(self, t, q, lift, opening):
        point = JointTrajectoryPoint(positions=[float(lift)])
        msg = JointTrajectory(joint_names=["lift_joint"], points=[point])
        msg.header.stamp = t
        self.lift.publish(msg)
        msg = JointState(name=["gripper"], position=[float(opening)])
        msg.header.stamp = t
        self.grip.publish(msg)
        msg = JointState(name=list(RIGHT), position=list(map(float, q)))
        msg.header.stamp = t
        self.arm.publish(msg)
        for k in self.counts:
            self.counts[k] += 1

    def move(self, target, seconds, initial=False, path=None):
        f = self.frame()
        if not f:
            raise RuntimeError("未收到同一采样时刻的 TF 和关节反馈")
        tstart, feedback, _ = f
        begin = (
            self.latest_q.copy()
            if self.continuous and self.latest_q is not None
            else np.array([feedback[n] for n in RIGHT])
        )
        start_lift = feedback["lift_joint"]
        model = self.desc["gripper"]
        start_grip = model["c_m"] + model["radius_m"] * np.sin(
            feedback["right_gripper_joint"] - model["phase_rad"]
        )
        # 轨迹按仿真时钟执行。七路观测的现实耗时可以超过轨迹时长的 50 倍；
        # 看门狗检查同步关节/TF 反馈是否停滞，避免在正常推进时半途取消动作。
        last_feedback_ns = ns(tstart)
        deadline = time.monotonic() + 100.0
        while time.monotonic() < deadline:
            self.check_stop()
            t, q_measured, poses = self.frame()
            if ns(t) > last_feedback_ns:
                last_feedback_ns = ns(t)
                deadline = time.monotonic() + 100.0
            u = np.clip((ns(t) - ns(tstart)) * 1e-9 / seconds, 0.0, 1.0)
            blend = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
            q = begin + (target - begin) * blend if path is None else path(blend)
            if self.continuous and self.last_motion_stamp != ns(t):
                self.last_motion_stamp = ns(t)
                gap = None
                if hasattr(self, "press_axis"):
                    wrist = poses["right_gripper_link"]
                    tip = wrist[:3, 3] + wrist[:3, :3] @ self.tip_local
                    gap = float((tip - self.face) @ self.press_axis)
                self.motion_samples.append(
                    [ns(t), self.phase, q.tolist(), [q_measured[n] for n in RIGHT], gap]
                )
            lift = start_lift + (-0.08 - start_lift) * blend if initial else -0.08
            width = start_grip + (0.0015 - start_grip) * blend if initial else 0.0015
            self.send(t, q, lift, float(np.clip(width, 0.0, 0.12)))
            if u >= 1:
                self.latest_q = target
                return
            time.sleep(0.025)
        raise TimeoutError("等待控制段的仿真时钟超时")

    def bind(self, first=False):
        _, feedback, poses = self.frame()
        wrist = poses["right_gripper_link"]
        if first:
            z = wrist[:3, 2]
            tips = []
            for n, points in self.desc["right_pad_collision_points"].items():
                m = poses[n]
                xyz = np.asarray(points) @ m[:3, :3].T + m[:3, 3]
                depths = xyz @ z
                tips.append(xyz[depths >= depths.max() - 0.0004].mean(axis=0))
            self.tip_local = wrist[:3, :3].T @ (np.mean(tips, axis=0) - wrist[:3, 3])
        tip = wrist[:3, 3] + wrist[:3, :3] @ self.tip_local
        q = np.array([feedback[n] for n in RIGHT])
        chain = PadKinematics.from_feedback(
            self.desc["right_arm_joint_frames"],
            [self.desc["joint_limits"][n] for n in RIGHT],
            poses,
            q,
            tip,
            wrist[:3, :3],
        )
        return chain, q

    def continuous_feed(self, cycle, chain, q, axis, orientation, limits):
        try:
            return press_curve(chain, q, self.face, axis, orientation, limits)
        except PressPathToleranceError as exc:
            # 接近途中底盘可能轻微转动。先在柜外按同帧 TF 对正，再用原容差复查进给。
            reason = str(exc)
        tip, wrist = chain.forward(q)
        gap = float((tip - self.face) @ axis)
        if gap < 0.05 or self.state(self.truth(f"alignment_{cycle}_before"))["pressed"]:
            raise RuntimeError("预按压位未留出对正净空") from None
        target = chain.inverse(self.face + max(gap, 0.075) * axis, orientation, q)
        delta = target - q
        if np.max(np.abs(delta)) > 0.3:
            raise RuntimeError("柜前对正需要切换 IK 分支")
        for u in np.linspace(0, 1, 65):
            predicted, _ = chain.forward(q + u * delta)
            if (predicted - self.face) @ axis < gap - 0.0015:
                raise RuntimeError("柜前对正将侵入当前指尖净空")
        seconds = max(
            0.45, 1.875 * np.max(np.abs(delta) / np.minimum(limits, 1.25)),
            np.sqrt(5.78 * np.abs(delta).max() / 2.5),
        )
        self.progress(f"第 {cycle} 次进给前在柜外对正")
        self.latest_q = q.copy()
        self.move(target, seconds)
        self.move(target, 0.15)
        chain, q = self.bind()
        tip_after, wrist_after = chain.forward(q)
        atomic_json(self.out / f"alignment_{cycle}.json", {
            "reason": reason, "command_sim_s": float(seconds + 0.15),
            "gap_before_m": gap, "gap_after_m": float((tip_after - self.face) @ axis),
            "angle_before_deg": float(np.degrees(Rotation.from_matrix(wrist @ orientation.T).magnitude())),
            "angle_after_deg": float(np.degrees(Rotation.from_matrix(wrist_after @ orientation.T).magnitude())),
        })
        self.progress("第一次按压" if cycle == 1 else "第二次按压")
        return press_curve(chain, q, self.face, axis, orientation, limits)

    def run(self, seed, at_cabinet):
        self.progress("正在连接 ROS 话题")
        deadline = time.monotonic() + 45
        while not (
            self.frame()
            and all(
                pub.get_subscription_count() for pub in [self.lift, self.arm, self.grip]
            )
        ):
            self.check_stop()
            if time.monotonic() > deadline:
                raise RuntimeError("外部 ROS 话题握手失败")
            time.sleep(0.05)
        device = next(d for d in self.desc["layout"]["devices"] if d["id"] == self.id)
        cabinet = device["pose"]
        rotation = Rotation.from_quat(cabinet["orientation"])
        dock = {
            "position": (
                cabinet["position"]
                + rotation.apply([1.125, -0.025, self.desc["starts"][0]["position"][2]])
            ).tolist(),
            "orientation": (rotation * Rotation.from_euler("z", 180.0, degrees=True))
            .as_quat()
            .tolist(),
        }
        body = {"seed": seed}
        if at_cabinet:
            body.update(robot_pose=dock, object_states={self.button: {"lit": False}})
        self.progress("正在复现种子初态")
        first = self.request("/sim/reset", body, "fixed_seed_rehearsal")
        self.episode = first["episode_id"]
        control = self.truth("repeat_initial")
        second = self.request("/sim/reset", body, "fixed_seed_acceptance")
        self.episode = second["episode_id"]
        baseline = self.truth("before")
        assert (
            first["actual_seed"] == second["actual_seed"] == seed
            and first["episode_id"] != self.episode
        )
        if (
            np.linalg.norm(
                np.asarray(baseline["robot_pose"]["position"]) - dock["position"]
            )
            > 0.025
            or self.state(baseline)["lit"]
        ):
            raise ValueError(
                "此种子的随机初态不在柜前灭灯工位。可用 --at-cabinet 指定姿态和初始灯态。"
            )
        assert (
            self.state(baseline)
            == self.state(control)
            == {"lit": False, "pressed": False}
        )
        assert not baseline["events"] and not control["events"]
        err = np.linalg.norm(
            np.array(control["robot_pose"]["position"])
            - baseline["robot_pose"]["position"]
        )
        if err > 0.002:
            raise RuntimeError(f"固定种子两次复位相差 {err} m")
        base_ns = baseline["stamp"]["sec"] * 10**9 + baseline["stamp"]["nanosec"]
        deadline = time.monotonic() + 20
        while ns(self.frame()[0]) < base_ns:
            self.check_stop()
            if time.monotonic() > deadline:
                raise TimeoutError("重置后未收到新时间戳")
            time.sleep(0.02)
        _, feedback, _ = self.frame()
        q = np.array([feedback[n] for n in RIGHT])
        self.progress("正在调整升降和夹爪")
        self.move(q, 1.65, True)
        self.move(q, 0.4)
        chain, q = self.bind(first=True)
        geo = self.desc["cabinet_geometry"][self.id]
        rest = geo["button_rest_map_pose"]
        r = Rotation.from_quat(rest["orientation"])
        self.face = np.array(rest["position"]) + r.apply(geo["button_face_local_m"])
        axis = r.apply(geo["axis_local"])
        side = r.apply([0, 1.0, 0])
        if side @ chain.reference_rotation[:, 0] < 0:
            side = -side
        orientation = np.column_stack((side, np.cross(-axis, side), -axis))
        self.press_axis = axis
        for seed_q in (
            np.array([0.1, 1.28, 1.95, 0.1, -1.65, -0.85]),
            q,
            np.array([0.2, 1.4, 1.3, -1.4, -1.5, -1.14]),
        ):
            try:
                approach = chain.inverse(self.face + 0.075 * axis, orientation, seed_q)
                break
            except ValueError:
                continue
        else:
            raise RuntimeError("外部 IK 找不到预按压姿态")
        print("外部 ROS 控制右臂接近", flush=True)
        self.progress("右臂正在接近 Btn05")
        limits = np.asarray([self.desc["max_joint_velocities"][n] for n in RIGHT])
        approach_seconds = 6.0
        if self.continuous:
            delta = np.abs(approach - q)
            # 五次启停的速度和加速度上界；按本次移动距离确定预对位用时。
            approach_seconds = max(
                2.2,
                1.875 * np.max(delta / np.minimum(limits, 1.25)),
                np.sqrt(5.78 * delta.max() / 2.5),
            )
        self.move(approach, approach_seconds)
        self.move(approach, 0.15 if self.continuous else 0.45)
        for i, expected in ((1, True), (2, False)):
            self.progress("第一次按压" if i == 1 else "第二次按压")
            chain, q = self.bind()
            if self.continuous:
                path, duration = self.continuous_feed(i, chain, q, axis, orientation, limits)
                target = path(1.0)
                self.move(target, duration, path=path)
                self.move(target, 0.18)
                snap = self.truth(f"cycle{i}_contact")
                if not self.state(snap)["pressed"]:
                    raise RuntimeError(f"第 {i} 次连续进给未产生有效按压")
            else:
                for gap in (0.035, 0.012, 0.003, -0.002, -0.005, -0.008):
                    q = chain.inverse(self.face + gap * axis, orientation, q)
                    self.move(q, 0.45)
                    self.move(q, 0.12)
                    snap = self.truth(f"cycle{i}_gap_{round(gap * 1000)}mm")
                    print(i, gap, self.state(snap), len(snap["events"]), flush=True)
                    if self.state(snap)["pressed"]:
                        break
                else:
                    raise RuntimeError(f"第 {i} 次外部按压未触发")
            assert self.state(snap)["lit"] == expected
            atomic_json(self.out / f"pressed_{i}.json", snap)
            chain, q = self.bind()
            retreat = chain.inverse(self.face + 0.065 * axis, orientation, q)
            self.progress("第一次松手并撤回" if i == 1 else "第二次松手并撤回")
            self.move(retreat, 0.85)
            self.move(retreat, 0.5)
            released = self.wait_for_release(i, expected)
            assert self.state(released) == {"lit": expected, "pressed": False}
            assert [e["action"] for e in released["events"]] == ["press", "release"] * i
            atomic_json(self.out / f"after_{i}.json", released)
        events = released["events"]
        assert [e["seq"] for e in events] == [1, 2, 3, 4]
        assert [e["state_after"]["lit"] for e in events] == [True, True, False, False]
        assert all(e["object_id"] == self.button for e in events)
        assert [
            e["stamp"]["sec"] * 10**9 + e["stamp"]["nanosec"] for e in events
        ] == sorted(e["stamp"]["sec"] * 10**9 + e["stamp"]["nanosec"] for e in events)
        assert self.request("/sim/status", label="terminal_status") == {
            "safety": "NORMAL",
            "error": "",
        }
        summary = {
            "passed": True,
            "policy": "reference_ik",
            "motion_profile": "continuous_press"
            if self.continuous
            else "incremental_press",
            "seed": seed,
            "episode_id": self.episode,
            "object": self.button,
            "initial_position_repeat_error_m": float(err),
            "initial_light": False,
            "after_first_release": True,
            "after_second_release": False,
            "events": events,
            "external_published_commands": self.counts,
            "domain": os.environ.get("ROS_DOMAIN_ID"),
            "http_base": self.url,
        }
        atomic_json(self.out / "acceptance.json", summary)
        print(json.dumps(summary, ensure_ascii=False), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--interfaces", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--url")
    p.add_argument("--stop-file", type=Path, help="工作台停止当前演示的协作标记")
    p.add_argument(
        "--at-cabinet",
        action="store_true",
        help="显式覆盖为该柜前站位并令 Btn05 初始灭；默认只发送种子",
    )
    p.add_argument("--device-id", default="cab_01")
    p.add_argument(
        "--continuous-press", action="store_true", help="使用连续笛卡尔进给参考轨迹"
    )
    args = p.parse_args()
    desc = json.loads(args.interfaces.read_text())
    if not 0 <= args.seed <= MAX_SEED or args.device_id not in desc["cabinet_geometry"]:
        p.error("此验收需要有效的固定种子和布置中的动力柜 ID")
    os.environ["ROS_DOMAIN_ID"] = str(desc["ros_domain_id"])
    endpoint = args.url or f"http://{desc['http']['host']}:{desc['http']['port']}"
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    client = Client(
        desc,
        endpoint,
        args.output,
        args.device_id,
        args.stop_file,
        args.continuous_press,
    )
    try:
        client.run(args.seed, args.at_cabinet)
    finally:
        if client.motion_samples:
            atomic_json(
                args.output / "motion.json",
                {
                    "columns": [
                        "sim_ns",
                        "phase",
                        "command_rad",
                        "actual_rad",
                        "tip_gap_m",
                    ],
                    "samples": client.motion_samples,
                },
            )
        client.executor.shutdown()
        client.thread.join()
        client.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
