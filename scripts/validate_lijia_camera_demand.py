"""在独占验收时用真实 Humble 订阅检查相机休眠、单腕取图、七路同帧和退订。"""

import json
import os
import time
from urllib.request import ProxyHandler, build_opener

import numpy as np
import rclpy
from agent_cameras import open_camera_groups, read_manifest
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


def main():
    url = os.environ["LIJIA_SIM_URL"]
    manifest = read_manifest(url)
    assert manifest["camera_streams"] == "on-demand"
    http = build_opener(ProxyHandler({}))

    def state():
        with http.open(url + "/sim/camera_state", timeout=5) as resp:
            return json.load(resp)

    def idle():
        deadline = time.monotonic() + 45
        first = None
        while time.monotonic() < deadline:
            current = state()
            if current["active_roles"]:
                first = None
            elif first is None:
                first = current
            elif current["sample_stamp_ns"] - first["sample_stamp_ns"] >= 500_000_000:
                assert current["render_steps"] == first["render_steps"]
                assert current["published_by_role"] == first["published_by_role"]
                return current
            time.sleep(0.15)
        raise TimeoutError("等待独占工位空闲或时钟推进超时")

    def four(node, msg_type, suffix):
        stamps = []
        def received(msg):
            assert msg.header.frame_id == "right_wrist_optical"
            if msg_type is Image:
                assert msg.encoding == "rgb8" and np.frombuffer(msg.data, np.uint8).std() > 0.5
            else:
                assert msg.k[0] > 0 and msg.k[4] > 0
            stamps.append(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
        sub = node.create_subscription(msg_type, "/robot/sim/cameras/right_wrist/" + suffix,
                                       received, qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 60
            while len(stamps) < 4 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
            assert len(stamps) >= 4 and all(b > a for a, b in zip(stamps, stamps[1:]))
            return {"stamps_ns": stamps, "state": state()}
        finally:
            node.destroy_subscription(sub)

    result = {"idle_before": idle()}
    rclpy.init(args=[], domain_id=manifest["ros_domain_id"])
    node = rclpy.create_node("verify_h012_wrist_on_demand")
    try:
        info = result["info_only"] = four(node, CameraInfo, "camera_info")
        assert info["state"]["render_steps"] == result["idle_before"]["render_steps"]
        wrist = result["wrist_only"] = four(node, Image, "rgb")
        assert wrist["state"]["active_roles"] == ["right_wrist"]
        before, after = info["state"]["published_by_role"], wrist["state"]["published_by_role"]
        assert {r for r in after if after[r] > before[r]} == {"right_wrist"}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result["idle_after_wrist"] = idle()
    with open_camera_groups(url) as reader:
        stamps = []
        for _ in range(12):
            group = reader.take(timeout=60)
            assert len(group.rgb) == 7 and len(group.depth) == 4
            assert all(img.std() > 0.5 for img in group.rgb.values())
            assert all(np.isfinite(img).any() for img in group.depth.values())
            stamps.append(group.stamp_ns)
        assert stamps[0] > wrist["stamps_ns"][-1] and all(b > a for a, b in zip(stamps, stamps[1:]))
        active = state()
        assert set(active["active_roles"]) == set(manifest["cameras"])
        result["whole_rig"] = {"stamps_ns": stamps, "rgb": sorted(group.rgb),
                               "depth": sorted(group.depth), "state": active}
    result["idle_after_rig"] = idle()
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
