"""在独立测试实例检查外部运动接口、错误、墙钟断流、重置和实例隔离。"""

import argparse
import json
import os
import signal
import threading
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from power_eval.protocol import atomic_json

from .contract import HEAD, LIFT, MAX_SEED, STEER, WHEELS
from .ros import CMD, FEEDBACK


def http(url, path, data=None, expected=200):
    req = Request(
        url + path,
        data=None if data is None else json.dumps(data).encode(),
        headers={"Content-Type": "application/json"},
    )
    try:
        response = urlopen(req, timeout=150)
    except HTTPError as exc:
        response = exc
    with response:
        result = json.load(response)
        assert response.status == expected, (response.status, result)
    if expected != 200:
        assert set(result) == {"error"} and result["error"]
    return result


def run(desc, out, pid, peer):
    url = f"http://{desc['http']['host']}:{desc['http']['port']}"
    os.environ["ROS_DOMAIN_ID"] = str(desc["ros_domain_id"])
    rclpy.init(args=[])
    node = rclpy.create_node("external_contract_motion_check")
    report = {"passed": False, "domain": desc["ros_domain_id"], "errors": {}}
    latest = [None]

    def got(m):
        latest[0] = (
            m.header.stamp,
            dict(zip(m.name, m.position)),
            dict(zip(m.name, m.velocity)),
        )

    node.create_subscription(JointState, "/joint_states", got, FEEDBACK)
    pubs = {
        g: node.create_publisher(JointTrajectory, f"/robot/sim/{g}/command", CMD)
        for g in ("head", "lift", "chassis")
    }
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def wait(pred, seconds=30):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if pred():
                return
            time.sleep(0.025)
        raise TimeoutError(str(latest[0])[:180])

    def send(g, names, positions, velocities=()):
        m = JointTrajectory(
            joint_names=list(names),
            points=[
                JointTrajectoryPoint(
                    positions=list(positions), velocities=list(velocities)
                )
            ],
        )
        m.header.stamp = latest[0][0]
        pubs[g].publish(m)

    def clock():
        t = latest[0][0]
        return t.sec + t.nanosec * 1.0e-9

    def stream(callback, duration):
        start = clock()
        deadline = time.monotonic() + 100
        while clock() - start < duration:
            if time.monotonic() > deadline:
                raise TimeoutError("仿真时钟未推进")
            callback()
            time.sleep(0.035)

    def endpoint(path, data=None, code=200):
        return http(url, path, data, code)

    def status():
        return endpoint("/sim/status")

    def truth():
        return endpoint("/sim/ground_truth")

    try:
        wait(
            lambda: latest[0] and all(p.get_subscription_count() for p in pubs.values())
        )
        assert all(
            len(node.get_subscriptions_info_by_topic(p.topic_name)) == 1
            for p in pubs.values()
        )
        peer_before = http(peer, "/sim/ground_truth") if peer else None
        for i, data in enumerate(
            (
                {"seed": True},
                {"seed": -2},
                {"seed": MAX_SEED + 1},
                {"robot_pose": {"position": [1, 2, 3], "orientation": [0, 0, 0, 2]}},
                {"object_states": {"missing": {"lit": False}}},
                {"object_states": {"cab_01/btn_05": {"lit": 0}}},
                {"object_states": {"cab_01/btn_05": {"lamp": False}}},
                {
                    "robot_pose": {
                        "position": [-55.0, -55.0, 0.33],
                        "orientation": [0, 0, 0, 1],
                    }
                },
            )
        ):
            report["errors"][f"reset_{i}"] = endpoint("/sim/reset", data, 400)["error"]
        report["errors"]["unknown_id"] = endpoint(
            "/sim/ground_truth?object_ids=missing", code=400
        )["error"]
        init = [endpoint("/sim/reset", {}) for _ in range(2)]
        assert init[0]["actual_seed"] != init[1]["actual_seed"] and all(
            0 <= r["actual_seed"] <= MAX_SEED for r in init
        )
        fixed = []
        for _ in range(2):
            result = endpoint("/sim/reset", {"seed": MAX_SEED})
            s = truth()
            assert s["events"] == [] and result["actual_seed"] == MAX_SEED
            fixed.append(s)
        assert fixed[0]["episode_id"] != fixed[1]["episode_id"]
        assert [o["state"] for o in fixed[0]["objects"]] == [
            o["state"] for o in fixed[1]["objects"]
        ]
        assert np.allclose(
            fixed[0]["robot_pose"]["position"],
            fixed[1]["robot_pose"]["position"],
            atol=0.002,
        )
        report["randomized"] = {
            "seeds": [r["actual_seed"] for r in init],
            "fixed_seed": MAX_SEED,
            "sample_pose": fixed[0]["robot_pose"],
            "sample_states": [o["state"] for o in fixed[0]["objects"]],
        }
        start = desc["starts"][-1]
        declared = desc["layout"]["devices"]
        buttons = [
            d["id"] + "/btn_05"
            for d in declared
            if d["type"] == "original_power_cabinet"
        ]
        overrides = {key: {"lit": not bool(i % 2)} for i, key in enumerate(buttons)}
        result = endpoint(
            "/sim/reset", {"seed": 42, "robot_pose": start, "object_states": overrides}
        )
        s = truth()
        assert s["episode_id"] == result["episode_id"] and len(s["objects"]) == len(
            declared
        ) + len(buttons)
        for key, v in overrides.items():
            sub = endpoint("/sim/ground_truth?object_ids=" + key)["objects"]
            assert len(sub) == 1 and sub[0]["state"]["lit"] == v["lit"]
        if len(declared) > 1:
            from urllib.parse import urlencode

            selected = declared[:2]
            sel = endpoint(
                "/sim/ground_truth?"
                + urlencode([("object_ids", d["id"]) for d in selected])
            )
            expected = {d["id"] for d in selected} | {
                d["id"] + "/btn_05"
                for d in selected
                if d["type"] == "original_power_cabinet"
            }
            assert {o["id"] for o in sel["objects"]} == expected
        wait(lambda: clock() >= s["stamp"]["sec"] + s["stamp"]["nanosec"] * 1e-9)
        for label, names, positions in (
            ("name", ["wrong"], [0.0]),
            ("dimension", list(HEAD), [0.0]),
            ("nonfinite", [HEAD[0]], [float("nan")]),
            ("limit", [HEAD[0]], [5.0]),
        ):
            stream(
                lambda names=names, positions=positions: send("head", names, positions),
                0.08,
            )
            assert status()["safety"] == "NORMAL" and status()["error"]
            report["errors"][label] = status()["error"]
        # 打乱全部 8 个名字；右、左轮符号直接采用交付模型。
        modules = desc["wheel_modules"]
        names = list(
            reversed(
                [n for m in modules for n in (m["steering_joint"], m["wheel_joint"])]
            )
        )
        wheel = {m["wheel_joint"]: m["wheel_sign"] * 0.45 for m in modules}

        def wheels(speed):
            send(
                "chassis",
                names,
                [0.05 if n in STEER else 0.0 for n in names],
                [wheel.get(n, 0.0) * speed for n in names],
            )

        def all_groups():
            wheels(1.0)
            send("head", HEAD, [0.10, 0.08])
            send("lift", LIFT, [-0.065])

        p0 = truth()["robot_pose"]["position"]
        stream(all_groups, 1.1)
        _, p, v = latest[0]
        report["moving"] = {
            "caster_rad": [p[n] for n in STEER],
            "wheel_rad_s": [v[n] for n in WHEELS],
            "lift_m": p[LIFT[0]],
            "head_rad": [p[n] for n in HEAD],
        }
        assert min(p[n] for n in STEER) > 0.02 and all(
            v[n] * wheel[n] > 0.018 for n in WHEELS
        )
        assert p[LIFT[0]] < -0.015 and p[HEAD[0]] > 0.035 and p[HEAD[1]] > 0.035
        assert status() == {"safety": "NORMAL", "error": ""}
        stream(lambda: send("head", [HEAD[0]], [0.025]), 0.6)
        assert abs(latest[0][1][HEAD[1]] - 0.08) < 0.02
        stream(lambda: None, 0.9)
        _, p, v = latest[0]
        report["watchdog_stop"] = {
            "wheel_rad_s": [v[n] for n in WHEELS],
            "steer_rad": [p[n] for n in STEER],
            "held_lift_m": p[LIFT[0]],
            "held_head_rad": [p[n] for n in HEAD],
        }
        assert max(abs(v[n]) for n in WHEELS) < 0.045
        assert all(abs(p[n] - 0.05) < 0.018 for n in STEER)
        assert (
            np.linalg.norm(np.array(truth()["robot_pose"]["position"])[:2] - p0[:2])
            > 0.008
        )
        h0 = p[LIFT[0]]
        stream(lambda: None, 0.35)
        assert abs(h0 - latest[0][1][LIFT[0]]) < 0.003
        if pid:
            cmd = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
            port = int(cmd[cmd.index(b"--port") + 1]) if b"--port" in cmd else 18771
            assert b"power_eval.unified" in cmd and port == desc["http"]["port"], cmd
            os.kill(pid, signal.SIGTSTP)
            time.sleep(0.6)
            frozen = truth()["stamp"]
            time.sleep(0.8)
            assert truth()["stamp"] == frozen
            if peer:
                peer_first = http(peer, "/sim/ground_truth")["stamp"]
                wait(lambda: http(peer, "/sim/ground_truth")["stamp"] != peer_first)
            os.kill(pid, signal.SIGCONT)
            wait(lambda: truth()["stamp"] != frozen)
            os.kill(pid, signal.SIGUSR1)
            wait(lambda: status()["safety"] == "ESTOP_TRIPPED")
            assert endpoint("/sim/reset", {}, 503)["error"]
            os.kill(pid, signal.SIGUSR2)
            wait(lambda: status()["safety"] == "NORMAL")
            report["paused_clock"] = frozen
            report["estop_and_release"] = True
        # 超时后新的控制仍可执行。
        stream(lambda: send("head", [HEAD[0]], [-0.06]), 0.6)
        assert latest[0][1][HEAD[0]] < -0.025
        if peer:
            peer_after = http(peer, "/sim/ground_truth")
            assert (
                peer_before["episode_id"] == peer_after["episode_id"]
                and peer_before["events"] == peer_after["events"]
            )
            assert peer_before["stamp"] != peer_after["stamp"]
            report["independent_peer"] = {
                "url": peer,
                "episode_id": peer_after["episode_id"],
                "events": len(peer_after["events"]),
                "before": peer_before["stamp"],
                "after": peer_after["stamp"],
            }
        report["passed"] = True
        print("运动、断流、重置、错误、隔离验收通过", flush=True)
    finally:
        atomic_json(out, report)
        executor.shutdown()
        thread.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--interfaces", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--local-instance-pid", type=int)
    p.add_argument("--peer")
    args = p.parse_args()
    run(
        json.loads(args.interfaces.read_text()),
        args.output,
        args.local_instance_pid,
        args.peer,
    )
