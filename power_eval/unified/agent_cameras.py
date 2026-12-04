"""在独立 Humble 客户端按物理时间戳接收所选 H012 相机的 RGB 与深度。"""

import argparse
import json
import time
from collections import Counter, deque
from contextlib import contextmanager
from dataclasses import dataclass, field
from urllib.request import ProxyHandler, build_opener

import numpy as np


@dataclass
class CameraGroup:
    stamp_ns: int
    rgb: dict = field(default_factory=dict)
    depth: dict = field(default_factory=dict)
    received_ns: dict = field(default_factory=dict)


def _pixels(msg, kind, config, role):
    width, height = config["width"], config["height"]
    rgb = kind == "rgb"
    shape = (height, width, 3) if rgb else (height, width)
    step = width * (3 if rgb else 4)
    if (
        msg.header.frame_id != role + "_optical"
        or (msg.width, msg.height) != (width, height)
        or msg.encoding != ("rgb8" if rgb else "32FC1")
        or msg.is_bigendian or msg.step != step or len(msg.data) != step * height
    ):
        raise ValueError(f"{role}/{kind} 的光学坐标、尺寸或编码与接口清单不符")
    # NumPy 视图持有 rclpy 消息的数据缓冲区，整组交给模型时可继续使用。
    return np.frombuffer(msg.data, dtype=np.uint8 if rgb else "<f4").reshape(shape)


class CameraGroupReader:
    def __init__(self, node, executor, cameras, *, roles=None, kinds=None):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        self.node, self.executor = node, executor
        self.pending, self.ready = {}, deque()
        self.recent = deque(maxlen=32)
        self.received, self.missing = Counter(), Counter()
        if roles is None:
            if len(cameras) != 7 or sum(bool(cfg["depth"]) for cfg in cameras.values()) != 4:
                raise ValueError("当前实例没有完整的七路 RGB 和四路深度配置")
        else:
            if isinstance(roles, str):
                raise ValueError("roles 应为机位名的序列")
            roles = tuple(roles)
            if not roles or len(set(roles)) != len(roles) or not set(roles) <= cameras.keys():
                raise ValueError(f"机位须非空、不重复且来自 {sorted(cameras)}")
            cameras = {role: cameras[role] for role in roles}
        if not all(cfg["publishing"] for cfg in cameras.values()):
            raise ValueError("所选机位中有未启用的相机")
        if kinds is not None:
            if isinstance(kinds, str):
                raise ValueError("kinds 应为通道名的序列")
            kinds = tuple(kinds)
            if not kinds or len(set(kinds)) != len(kinds) or set(kinds) - {"rgb", "depth"}:
                raise ValueError("kinds 仅接受不重复的 rgb 或 depth")
            if "depth" in kinds and any(not cfg["depth"] for cfg in cameras.values()):
                raise ValueError("所选机位中有不支持深度的相机")
        self.channels = {
            (role, kind) for role, cfg in cameras.items()
            for kind in (kinds or (("rgb", "depth") if cfg["depth"] else ("rgb",)))
        }
        for role, kind in sorted(self.channels):
            node.create_subscription(
                Image, f"/robot/sim/cameras/{role}/{kind}",
                lambda msg, r=role, k=kind: self._receive(msg, r, k, cameras[r]),
                qos_profile_sensor_data,
            )

    def _receive(self, msg, role, kind, config):
        received_ns = time.time_ns()
        stamp = msg.header.stamp
        key = stamp.sec * 1_000_000_000 + stamp.nanosec
        if key in self.recent:
            return
        group = self.pending.get(key)
        if group is None:
            group = self.pending[key] = CameraGroup(key)
        if (role, kind) not in group.received_ns:
            target = group.rgb if kind == "rgb" else group.depth
            target[role] = _pixels(msg, kind, config, role)
            group.received_ns[role, kind] = received_ns
            self.received[role, kind] += 1
        if len(group.received_ns) == len(self.channels):
            self.ready.append(self.pending.pop(key))
            self.recent.append(key)
        # Best Effort 丢图时限制在途内存。缺的通道单独计数，不拿别的时间戳补。
        if len(self.pending) > 8:
            old = self.pending.pop(min(self.pending))
            self.missing.update(self.channels - old.received_ns.keys())

    def take(self, timeout=60.0):
        deadline = time.monotonic() + timeout
        while not self.ready:
            remain = deadline - time.monotonic()
            if remain <= 0:
                raise TimeoutError("期限内未收齐所选图像通道同一仿真时间戳的数据")
            self.executor.spin_once(timeout_sec=min(remain, 0.2))
        return self.ready.popleft()


def read_manifest(url):
    endpoint = url.rstrip("/") + "/sim/interfaces.json"
    with build_opener(ProxyHandler({})).open(endpoint, timeout=8) as response:
        return json.load(response)


@contextmanager
def open_camera_groups(url, *, roles=None, kinds=None):
    """使用进程启动时选定的 Fast DDS 配置，创建独立的只读 ROS 节点。"""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    manifest = read_manifest(url)
    context = Context()
    rclpy.init(args=[], context=context, domain_id=manifest["ros_domain_id"])
    try:
        node = rclpy.create_node("h012_agent_images", context=context)
        try:
            executor = SingleThreadedExecutor(context=context)
            try:
                executor.add_node(node)
                yield CameraGroupReader(node, executor, manifest["cameras"], roles=roles, kinds=kinds)
            finally:
                executor.shutdown()
        finally:
            node.destroy_node()
    finally:
        context.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True, help="实例 HTTP 地址，含端口")
    parser.add_argument("--count", type=int, default=12, help="要验证的完整观测组数")
    parser.add_argument("--roles", nargs="+", help="仅订阅指定机位，例如 head right_wrist；默认订阅全部机位")
    parser.add_argument("--kinds", nargs="+", choices=("rgb", "depth"), help="需要的图像通道，默认取各机位支持的全部通道")
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count 至少为 1")
    with open_camera_groups(args.url, roles=args.roles, kinds=args.kinds) as reader:
        first = reader.take()
        begin = max(first.received_ns.values())
        last = first
        for _ in range(args.count - 1):
            last = reader.take()
        elapsed = (max(last.received_ns.values()) - begin) * 1e-9
        sec, nanosec = divmod(last.stamp_ns, 1_000_000_000)
        print(json.dumps({
            "complete_groups": args.count, "groups_per_wall_second": (args.count - 1) / elapsed if elapsed > 0 else None,
            "sim_stamp": {"sec": sec, "nanosec": nanosec},
            "first_stamp_ns": first.stamp_ns, "last_stamp_ns": last.stamp_ns,
            "rgb": sorted(last.rgb), "depth": sorted(last.depth),
        }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
