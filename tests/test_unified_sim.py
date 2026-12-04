import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import ProxyHandler, build_opener, urlopen

from power_eval.unified.contract import (
    MAX_SEED,
    STEER,
    WHEELS,
    pose,
    reset_plan,
    select,
    trajectory,
)
from power_eval.unified.http_api import Api


def point(names, positions, speeds=()):
    p = SimpleNamespace(
        positions=positions,
        velocities=speeds,
        accelerations=[],
        effort=[],
        time_from_start=SimpleNamespace(sec=0, nanosec=0),
    )
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=""), joint_names=names, points=[p]
    )


class UnifiedContractTest(unittest.TestCase):
    def test_chassis_arrays_follow_joint_names(self):
        names = list(reversed([*STEER, *WHEELS]))
        positions = [0.1 * i if n in STEER else 0.0 for i, n in enumerate(names)]
        velocities = [0.2 * i if n in WHEELS else 0.0 for i, n in enumerate(names)]
        bounds = dict.fromkeys(names, (-2.0, 2.0))
        caps = dict.fromkeys(names, 2.0)
        pos, speed = trajectory(
            "chassis", point(names, positions, velocities), bounds, caps
        )
        self.assertEqual(pos, {n: v for n, v in zip(names, positions) if n in STEER})
        self.assertEqual(
            speed, {n: v for n, v in zip(names, velocities) if n in WHEELS}
        )
        velocities[-1] = 0.2
        with self.assertRaises(ValueError):
            trajectory("chassis", point(names, positions, velocities), bounds, caps)

    def test_partial_head_and_immediate_motion_only(self):
        m = point(["head_yaw_joint"], [0.12])
        lo = {"head_yaw_joint": (-0.2, 0.2)}
        self.assertEqual(trajectory("head", m, lo, {}), ({"head_yaw_joint": 0.12}, {}))
        m.points[0].time_from_start.nanosec = 1
        with self.assertRaises(ValueError):
            trajectory("head", m, lo, {})
        m.points *= 2
        with self.assertRaises(ValueError):
            trajectory("head", m, lo, {})

    def test_seed_override_and_invalid_finite_pose(self):
        starts = [{"position": [2, 3, 0.33], "orientation": [0, 0, 0, 1]}]
        a = reset_plan({"seed": MAX_SEED}, ["b", "a"], starts)
        b = reset_plan({"seed": MAX_SEED}, ["a", "b"], starts)
        self.assertEqual(a, b)
        changed = reset_plan(
            {
                "seed": MAX_SEED,
                "object_states": {"a/btn_05": {"lit": not a[2]["a/btn_05"]}},
            },
            ["a", "b"],
            starts,
        )
        self.assertEqual(a[2]["b/btn_05"], changed[2]["b/btn_05"])
        for seed in (True, 1.5, -2, MAX_SEED + 1):
            with self.assertRaises(ValueError):
                reset_plan({"seed": seed}, ["a"], starts)
        for n in (float("nan"), float("inf"), 10**400):
            with self.assertRaises(ValueError):
                pose({"position": [n, 0, 0], "orientation": [0, 0, 0, 1]})

    def test_filter_keeps_original_event_sequence(self):
        objs = [
            {"id": i, "parent_id": p}
            for i, p in (("a", None), ("a/btn_05", "a"), ("b", None), ("b/btn_05", "b"))
        ]
        s = {
            "objects": objs,
            "episode_id": "one",
            "robot_pose": {"position": [1, 2, 3]},
            "events": [
                {"seq": i, "object_id": k}
                for i, k in enumerate(
                    ("b/btn_05", "a/btn_05", "b/btn_05", "a/btn_05"), 1
                )
            ],
        }
        for query in (["a"], ["a/btn_05"]):
            filtered = select(s, query)
            self.assertEqual([e["seq"] for e in filtered["events"]], [2, 4])
            self.assertEqual(filtered["robot_pose"], s["robot_pose"])
        with self.assertRaises(ValueError):
            select(s, ["missing"])

    def test_http_cannot_serve_stale_truth_on_fault(self):
        api = Api("127.0.0.1", 0)
        url = "http://127.0.0.1:" + str(api.server.server_port)

        def call(path):
            try:
                resp = urlopen(url + path, timeout=2)
            except HTTPError as exc:
                resp = exc
            with resp:
                return resp.status, json.load(resp)

        try:
            self.assertEqual(call("/sim/status")[0], 503)
            api.publish({"objects": [], "events": []}, "NORMAL", "")
            self.assertEqual(call("/sim/ground_truth")[0], 200)
            self.assertEqual(call("/sim/camera_state")[0], 503)
            cameras = {"policy": "on-demand", "active_roles": [], "render_steps": 0}
            api.update_camera_state(cameras)
            self.assertEqual(call("/sim/camera_state"), (200, cameras))
            api.fault("测试故障")
            self.assertEqual(
                call("/sim/status"), (200, {"safety": "LOCKED", "error": "测试故障"})
            )
            self.assertEqual(call("/sim/ground_truth"), (500, {"error": "测试故障"}))
            self.assertEqual(call("/sim/camera_state")[0], 503)
        finally:
            api.close()

    def test_lan_listener_shares_the_episode_and_serves_client_files(self):
        http = build_opener(ProxyHandler({}))
        with TemporaryDirectory() as directory:
            config = Path(directory) / "ros2.xml"
            config.write_bytes(b"<profiles/>")
            api = Api("127.0.0.1", 0, viewer={"id": "gui"}, lan_address="127.0.0.2",
                      downloads={"/sim/ros2.xml": (config, "application/xml")})
            primary = f"http://127.0.0.1:{api.server.server_port}"
            lan = f"http://127.0.0.2:{api.server.server_port}"
            try:
                sample = {"episode_id": "one", "objects": [], "events": []}
                api.publish(sample, "NORMAL", "")
                for address in (primary, lan):
                    with http.open(address + "/sim/ground_truth", timeout=2) as response:
                        self.assertEqual(json.load(response), sample)
                with http.open(lan + "/sim/ros2.xml", timeout=2) as response:
                    self.assertEqual(response.read(), config.read_bytes())
                with self.assertRaises(HTTPError) as err:
                    http.open(lan + "/viewer/session", timeout=2)
                self.assertEqual(err.exception.code, 404)
                with http.open(primary + "/viewer/session", timeout=2) as response:
                    self.assertEqual(json.load(response), {"id": "gui"})
            finally:
                api.close()
