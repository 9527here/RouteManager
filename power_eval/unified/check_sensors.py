"""从独立 Humble 进程验证实际线上的数据、QoS、采样时间与 TF。"""

import argparse
import itertools
import json
import os
import time
from collections import defaultdict
from pathlib import Path

import numpy as np
import rclpy
from PIL import Image as Pillow
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from tf2_msgs.msg import TFMessage

from power_eval.protocol import atomic_json

from .contract import DEPTH, HEAD, LIFT, ROLES, STEER, WHEELS
from .ros import DYNAMIC_TF, FEEDBACK, STATIC


def nanos(t):
    assert 0 <= t.nanosec < 10**9 and t.sec >= 0
    return t.sec * 10**9 + t.nanosec


def run(desc, out):
    if desc.get("camera_streams") == "off":
        raise ValueError(
            "此实例为 GUI 流畅观看模式，七路相机已关闭。请用完整相机实例的 interfaces.json 进行传感器验收。"
        )
    os.environ["ROS_DOMAIN_ID"] = str(desc["ros_domain_id"])
    rclpy.init(args=[])
    node = rclpy.create_node("external_sensor_contract_check")
    received = defaultdict(dict)
    samples, static, dynamics, joint_stamps, clocks, clouds = {}, {}, {}, {}, [], {}
    qos_report = {}
    tf_root = desc.get("tf_root", "map")
    robot_local_tf = tf_root == "base_link"

    def subscribe(kind, name, callback, qos=FEEDBACK):
        node.create_subscription(kind, name, callback, qos)
        qos_report[name] = None

    def image(role, kind, m):
        assert m.header.frame_id == role + "_optical" and m.is_bigendian == 0
        t = nanos(m.header.stamp)
        calibration = desc["cameras"][role]
        assert (m.width, m.height) == (calibration["width"], calibration["height"])
        assert len(m.data) == m.step * m.height
        if kind == "rgb":
            assert m.encoding == "rgb8" and m.step == m.width * 3
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            assert a.std() > 0.5 and a.max() > 10
            samples.setdefault(role, a.copy())
            stats = {
                "min": int(a.min()),
                "max": int(a.max()),
                "std": round(float(a.std()), 2),
            }
        else:
            assert m.encoding == "32FC1" and m.step == m.width * 4
            a = np.frombuffer(m.data, "<f4")
            good = np.isfinite(a)
            assert good.any() and np.all(a[good] > 0) and not np.isinf(a).any()
            stats = {
                "finite": int(good.sum()),
                "invalid_nan": int(np.isnan(a).sum()),
                "median_z_m": float(np.median(a[good])),
            }
        received[role].setdefault(t, {})[kind] = stats

    def info(role, m):
        cfg = desc["cameras"][role]
        assert m.header.frame_id == role + "_optical"
        assert [m.width, m.height] == [cfg["width"], cfg["height"]]
        assert (
            m.k[0] > 0
            and m.k[4] > 0
            and np.allclose(m.k, cfg["k"])
            and np.allclose(m.d, cfg["d"])
        )
        assert (
            m.distortion_model == cfg["distortion_model"]
            and np.allclose(m.r, np.eye(3).ravel())
            and np.allclose(m.p, cfg["p"])
        )
        assert not any(
            (
                m.binning_x,
                m.binning_y,
                m.roi.width,
                m.roi.height,
                m.roi.x_offset,
                m.roi.y_offset,
                m.roi.do_rectify,
            )
        )
        received[role].setdefault(nanos(m.header.stamp), {})["info"] = True

    def tf(m, target, static_tf=False):
        if not m.transforms:
            return
        complete = {}
        t = nanos(m.transforms[0].header.stamp)
        for v in m.transforms:
            assert v.child_frame_id not in complete and nanos(v.header.stamp) == t
            q = v.transform.rotation
            assert abs(np.linalg.norm([q.x, q.y, q.z, q.w]) - 1.0) < 1e-5
            complete[v.child_frame_id] = v.header.frame_id
        if static_tf:
            target.update(complete)
        else:
            target[t] = complete

    def point(side, m):
        assert m.header.frame_id == side + "_lidar" and m.height == 1 and m.width > 0
        assert not m.is_bigendian and m.data and len(m.data) == m.row_step * m.height
        assert [(f.name, f.datatype, f.count, f.offset) for f in m.fields] == [
            (v, 7, 1, 4 * i) for i, v in enumerate("xyz")
        ]
        assert m.point_step == 12 and m.row_step == m.width * 12
        xyz = np.frombuffer(m.data, "<f4").reshape(-1, 3)
        assert (
            bool(m.is_dense) == bool(np.isfinite(xyz).all()) and np.isfinite(xyz).any()
        )
        clouds.setdefault(side, {})[nanos(m.header.stamp)] = len(xyz)

    def joints(m):
        assert len(m.name) == len(m.position) == len(m.velocity) and len(
            set(m.name)
        ) == len(m.name)
        assert {*STEER, *WHEELS, *LIFT, *HEAD} <= set(m.name)
        assert np.isfinite(m.position).all() and np.isfinite(m.velocity).all()
        joint_stamps[nanos(m.header.stamp)] = len(m.name)

    for role in ROLES.values():
        prefix = "/robot/sim/cameras/" + role + "/"
        subscribe(Image, prefix + "rgb", lambda m, r=role: image(r, "rgb", m))
        if role in DEPTH:
            subscribe(Image, prefix + "depth", lambda m, r=role: image(r, "depth", m))
        subscribe(CameraInfo, prefix + "camera_info", lambda m, r=role: info(r, m))
    subscribe(TFMessage, "/tf", lambda m: tf(m, dynamics), DYNAMIC_TF if robot_local_tf else FEEDBACK)
    subscribe(TFMessage, "/tf_static", lambda m: tf(m, static, True), STATIC)
    subscribe(Clock, "/clock", lambda m: clocks.append(nanos(m.clock)))
    subscribe(JointState, "/joint_states", joints)
    for s, topic in (("front", "/lidar_points"), ("rear", "/lidar_points_rear")):
        subscribe(PointCloud2, topic, lambda m, side=s: point(side, m))
    try:
        deadline = time.monotonic() + 90.0
        common = set()
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            stamps = []
            for r in ROLES.values():
                required = {"rgb", "info", "depth"} if r in DEPTH else {"rgb", "info"}
                stamps.append({t for t, v in received[r].items() if set(v) == required})
            common = set.intersection(*stamps) & set(dynamics)
            if (
                len(common) >= 12
                and static
                and all(len(clouds.get(s, {})) >= 12 for s in ("front", "rear"))
            ):
                break
        assert (
            len(common) >= 4 and static and len(joint_stamps) >= 3 and len(clocks) > 2
        ), (len(common), list(received), len(static), len(clocks))
        for name in qos_report:
            publishers = node.get_publishers_info_by_topic(name)
            assert len(publishers) == 1, (name, len(publishers))
            qos = publishers[0].qos_profile
            if name == "/tf_static":
                assert (
                    qos.reliability == ReliabilityPolicy.RELIABLE
                    and qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
                )
            elif name == "/tf" and robot_local_tf:
                assert (
                    qos.reliability == ReliabilityPolicy.RELIABLE
                    and qos.durability == DurabilityPolicy.VOLATILE
                )
            else:
                assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
            # Fast DDS 的远端发现可能以 UNKNOWN 深度报告 history；发送端契约另读本地注册值。
            qos_report[name] = {
                "publishers": len(publishers),
                "reliability": qos.reliability.name,
                "durability": qos.durability.name,
                "dds_reported_depth": qos.depth,
            }
        expected = {
            "base_link",
            "lift_top_link",
            "head_link",
            "ground_reference",
            "front_lidar",
            "rear_lidar",
            "right_arm_base_link",
            "left_arm_base_link",
            *(r + "_optical" for r in ROLES.values()),
        }
        for t in common:
            assert not static.keys() & dynamics[t].keys()
            edges = {**static, **dynamics[t]}
            if robot_local_tf:
                assert "base_link" not in edges
            for child in expected:
                seen = set()
                while child != tf_root:
                    assert child not in seen
                    seen.add(child)
                    child = edges[child]
        timestamps = sorted(common)
        assert all(b >= a for a, b in itertools.pairwise(clocks))
        assert all(
            t in dynamics
            for by_time in clouds.values()
            for t in by_time
            if timestamps[0] <= t <= timestamps[-1]
        )

        def rate(times):
            return 1e9 / float(np.median(np.diff(sorted(times))))

        stream_stamps = {
            r: {
                k: sorted(t for t, v in received[r].items() if k in v)
                for k in received[r][timestamps[-1]]
            }
            for r in ROLES.values()
        }
        stream_rates = {
            r: {k: rate(times) for k, times in groups.items()}
            for r, groups in stream_stamps.items()
        }
        report = {
            "passed": False,
            "domain": desc["ros_domain_id"],
            "shared_camera_tf_stamps_ns": timestamps,
            "received_stamps_ns": stream_stamps,
            "rates_by_camera_and_channel": stream_rates,
            "complete_batch_received_hz": rate(timestamps),
            "joint_rate_sim_hz": rate(joint_stamps),
            "joints": max(joint_stamps.values()),
            "static_tf_edges": len(static),
            "dynamic_tf_edges": len(dynamics[timestamps[-1]]),
            "qos": qos_report,
            "sensors": {r: received[r][timestamps[-1]] for r in ROLES.values()},
            "lidar": {
                s: {"points_per_scan": list(d.values())[-4:], "sim_hz": rate(d)}
                for s, d in clouds.items()
            },
        }
        out.mkdir(parents=True, exist_ok=True)
        atomic_json(out / "ros_sensors.json", report)
        checks = [
            ("camera", hz) for rates in stream_rates.values() for hz in rates.values()
        ]
        for k, actual in [
            *checks,
            ("joint", report["joint_rate_sim_hz"]),
            *(("lidar", report["lidar"][s]["sim_hz"]) for s in clouds),
        ]:
            assert (
                abs(actual - desc["frequency_sim_hz"][k])
                < 0.1 * desc["frequency_sim_hz"][k]
            ), (k, actual)
        report["passed"] = True
        for r, a in samples.items():
            Pillow.fromarray(a).save(out / (r + ".jpg"), quality=91)
        atomic_json(out / "ros_sensors.json", report)
        print(
            "七路相机、四路深度、两路点云、TF 与时钟已验",
            report["joint_rate_sim_hz"],
            flush=True,
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--interfaces", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    run(json.loads(args.interfaces.read_text()), args.output)
