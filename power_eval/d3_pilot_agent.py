"""独立 ACT 示例，通过现有 H012 ROS 话题运行 D3 026，按曝光戳配对关节和图像。"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

from .unified.contract import ARM_COMMAND_TOPICS, RIGHT, stamp


def run(args):
    if args.domain == 181 or os.environ.get("ROS_DOMAIN_ID") != str(args.domain):
        raise ValueError("026 Agent 试点仅允许与当前环境一致的隔离 ROS 域")
    sys.path.insert(0, os.environ["H012_ROS_BINDINGS"])
    import rclpy
    from builtin_interfaces.msg import Time
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from sensor_msgs.msg import JointState

    from .integrations import prepare_lerobot
    from .policies import LeRobotPolicy
    from .unified.agent_cameras import CameraGroupReader
    from .unified.ros import CMD, FEEDBACK

    prepare_lerobot()
    agent = LeRobotPolicy(args.checkpoint, args.device, robot_type="h012_full")
    agent.reset({}, args.instruction, args.seed)
    setup = json.loads(args.setup.read_text())
    model = setup["gripper"]
    rclpy.init(args=[])
    node = rclpy.create_node("d3_026_external_act")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        joints = {}

        def on_joints(message):
            t = message.header.stamp
            joints[1_000_000_000 * t.sec + t.nanosec] = dict(zip(message.name, message.position, strict=True))
            if len(joints) > 32:
                joints.pop(next(iter(joints)))

        node.create_subscription(JointState, "/joint_states", on_joints, FEEDBACK)
        reader = CameraGroupReader(node, executor, setup["cameras"], roles=("right_wrist",), kinds=("rgb",))
        arm = node.create_publisher(JointState, ARM_COMMAND_TOPICS["arm"], CMD)
        grip = node.create_publisher(JointState, ARM_COMMAND_TOPICS["gripper"], CMD)
        args.ready.write_text("ready\n")
        print("独立 ACT 已加载，等待同戳观测", flush=True)
        for step in range(args.horizon):
            frame = reader.take(timeout=45)
            deadline = time.monotonic() + 8
            while frame.stamp_ns not in joints and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            if frame.stamp_ns not in joints:
                raise TimeoutError(f"未收齐 {frame.stamp_ns} 的关节反馈")
            q = joints.pop(frame.stamp_ns)
            native = q["right_gripper_joint"]
            width = model["c_m"] + model["a_m"] * math.cos(native) + model["b_m"] * math.sin(native)
            observation = {"agent_pos": np.array([*(q[n] for n in RIGHT), width], dtype=np.float32),
                           "pixels": {"wrist": frame.rgb["right_wrist"]}}
            started = time.perf_counter_ns()
            action, _ = agent.act(observation, args.instruction)
            if action.shape != (7,) or not np.isfinite(action).all():
                raise ValueError("ACT 输出须为有限的七维动作")
            msg_time = Time(**stamp(frame.stamp_ns))
            target = JointState(name=list(RIGHT), position=action[:6].astype(float).tolist())
            target.header.stamp = msg_time
            width_msg = JointState(name=["gripper"], position=[float(action[6])])
            width_msg.header.stamp = msg_time
            arm.publish(target)
            grip.publish(width_msg)
            print(json.dumps({"step": step + 1, "observation_stamp_ns": frame.stamp_ns,
                              "model_ms": (time.perf_counter_ns() - started) / 1e6}), flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--device", default="cuda")
    parser.add_argument("--setup", type=Path, required=True)
    parser.add_argument("--ready", type=Path, required=True)
    parser.add_argument("--instruction", required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--horizon", type=int, required=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
