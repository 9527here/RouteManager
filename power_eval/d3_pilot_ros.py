"""Expose the isolated D3 task at its existing H012 ROS control topics."""

import math
from threading import Condition, Thread
from time import monotonic

import numpy as np

from .unified.contract import ARM_COMMAND_TOPICS, RIGHT, stamp, vector


class PilotROS:
    """Exchange one stamped observation for one complete arm and gripper action."""

    def __init__(self, world, *, command_timeout=15.0):
        import rclpy
        from builtin_interfaces.msg import Time
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image, JointState
        from tf2_msgs.msg import TFMessage

        from .unified.ros import CMD, DYNAMIC_TF, FEEDBACK, STATIC

        if not math.isfinite(command_timeout) or command_timeout <= 0:
            raise ValueError("ROS 指令等待时限须为正数")
        self.world = world
        self.command_timeout = command_timeout
        self.joint_names = tuple(world.arm.shared_metatype.dof_names)
        limits = world.arm.get_dof_limits()[0]
        self.limits = np.asarray([limits[self.joint_names.index(name)] for name in RIGHT])
        self.max_width = float(world.model["opening_max_m"])
        self.condition = Condition()
        self.context = Context()
        self.node = None
        self.executor = None
        self.thread = None
        self.closed = False
        self.start_case(False)
        self.Time, self.Clock, self.JointState, self.TFMessage = Time, Clock, JointState, TFMessage
        self.cameras = {}
        rclpy.init(args=[], context=self.context)
        try:
            self.node = rclpy.create_node("h012_d3_pilot", context=self.context)
            self.clock = self.node.create_publisher(Clock, "/clock", FEEDBACK)
            self.joints = self.node.create_publisher(JointState, "/joint_states", FEEDBACK)
            self.tf = self.node.create_publisher(TFMessage, "/tf", DYNAMIC_TF)
            self.static_tf = self.node.create_publisher(TFMessage, "/tf_static", STATIC)
            for group in ("arm", "gripper"):
                self.node.create_subscription(
                    JointState, ARM_COMMAND_TOPICS[group],
                    lambda msg, group=group: self._receive(group, msg), CMD,
                )
            if world.rig is not None:
                for role in ("wrist", "chest"):
                    if role not in world.rig.views:
                        continue
                    topic_role = "right_wrist" if role == "wrist" else role
                    prefix = f"/robot/sim/cameras/{topic_role}/"
                    calibration = world.rig.calibration[role]
                    self.cameras[role] = (
                        topic_role + "_optical",
                        self.node.create_publisher(Image, prefix + "rgb", FEEDBACK),
                        self.node.create_publisher(CameraInfo, prefix + "camera_info", FEEDBACK),
                        self._camera_info(CameraInfo, calibration),
                    )
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self.thread = Thread(target=self.executor.spin, daemon=True)
            self.thread.start()
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _camera_info(CameraInfo, calibration):
        k = np.asarray(calibration["intrinsics"], dtype=float)
        if k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
            raise ValueError("D3 试点评测相机缺少有效的原生标定")
        d = list(calibration["distortion"] or ())
        p = np.column_stack((k, np.zeros(3)))
        return CameraInfo(
            width=640, height=480, distortion_model="rational_polynomial" if len(d) == 8 else "plumb_bob",
            d=d, k=k.ravel().tolist(), r=np.eye(3).ravel().tolist(), p=p.ravel().tolist(),
        )

    def start_case(self, allow_commands):
        with self.condition:
            self.allow_commands = bool(allow_commands)
            self.current_stamp_ns = None
            self.pending = {}
            self.errors = {}
            self.feedback = ()
            self.last_command = None
            self.static_sent = False

    def reset(self, observation, instruction, seed):
        """The observation publisher has already set the stamp for the first step."""

    def _receive(self, group, msg):
        with self.condition:
            time = msg.header.stamp
            ns = time.sec * 1_000_000_000 + time.nanosec
            if not self.allow_commands or ns != self.current_stamp_ns or not 0 <= time.nanosec < 1_000_000_000:
                return
            try:
                names = tuple(msg.name)
                if group == "arm":
                    if len(names) != len(RIGHT) or set(names) != set(RIGHT):
                        raise ValueError("须提供六个右臂关节名")
                    positions = dict(zip(names, vector(list(msg.position), len(RIGHT)), strict=True))
                    q = np.array([positions[name] for name in RIGHT])
                    if np.any(q < self.limits[:, 0]) or np.any(q > self.limits[:, 1]):
                        raise ValueError("右臂弧度目标超限")
                    value = q
                else:
                    if names != ("gripper",):
                        raise ValueError("夹爪关节名须为 gripper")
                    (value,) = vector(list(msg.position), 1)
                    if not 0 <= value <= self.max_width:
                        raise ValueError("夹爪的米制开口超限")
                self.pending[group] = value
                self.errors.pop(group, None)
            except (TypeError, ValueError, OverflowError) as exc:
                self.errors[group] = str(exc)
            self.condition.notify_all()

    def publish(self, obs, images, stamp_ns):
        from std_msgs.msg import Header

        from .unified.sensors import pack_image

        t = self.Time(**stamp(stamp_ns))
        q = self.world.arm.get_dof_positions()[0]
        velocity = self.world.arm.get_dof_velocities()[0]
        if not np.isfinite(q).all() or not np.isfinite(velocity).all():
            raise RuntimeError("D3 试点评测收到无效关节反馈")
        feedback = [
            (self.clock, self.Clock(clock=t)),
            (self.joints, self.JointState(header=Header(stamp=t), name=list(self.joint_names),
                                        position=q.tolist(), velocity=velocity.tolist())),
        ]
        feedback.extend(self._transforms(t))
        for role, image in images.items():
            frame, rgb_pub, info_pub, info = self.cameras[role]
            if image.shape != (480, 640, 3) or image.dtype != np.uint8:
                raise ValueError(f"D3 相机 {role} 需要原生 640×480 RGB")
            header = Header(stamp=t, frame_id=frame)
            info.header = header
            feedback.extend(((info_pub, info), (rgb_pub, pack_image(header, image, "rgb8"))))
        with self.condition:
            self.current_stamp_ns = stamp_ns
            self.pending.clear()
            self.errors.clear()
            self.feedback = tuple(feedback)
        self._publish_feedback(feedback)

    def _transforms(self, stamp):
        from .unified.frames import matrix, transform

        if not self.cameras:
            return []
        links = self.world.arm.get_link_transforms()[0]
        base = matrix(links[self.world.links["base_link"]])
        dynamic = {}
        static = []
        for role, (frame, _, _, _) in self.cameras.items():
            parent, usd_mount, _ = self.world.rig.views[role]
            if parent != "base_link" and parent not in dynamic:
                parent_pose = matrix(links[self.world.links[parent]])
                dynamic[parent] = transform("base_link", parent, np.linalg.solve(base, parent_pose), stamp)
            if not self.static_sent:
                static.append(transform(parent, frame, usd_mount @ np.diag((1, -1, -1, 1)), stamp))
        packets = [(self.tf, self.TFMessage(transforms=list(dynamic.values())))]
        if static:
            packets.append((self.static_tf, self.TFMessage(transforms=static)))
        self.static_sent = True
        return packets

    @staticmethod
    def _publish_feedback(feedback):
        for publisher, msg in feedback:
            publisher.publish(msg)

    def act(self, observation, instruction):
        deadline = monotonic() + self.command_timeout
        next_feedback_at = monotonic() + 0.25
        while True:
            with self.condition:
                if not self.allow_commands or self.current_stamp_ns is None or self.closed:
                    raise RuntimeError("D3 ROS 试点评测没有等待指令的当前观测")
                if self.pending.keys() == {"arm", "gripper"}:
                    q, width = self.pending["arm"], self.pending["gripper"]
                    self.last_command = {"stamp_ns": self.current_stamp_ns, "right_arm_rad": q.tolist(),
                                         "gripper_width_m": width}
                    self.current_stamp_ns = None
                    self.pending.clear()
                    return np.r_[q, width], False
                now = monotonic()
                if now >= deadline:
                    missing = ", ".join(sorted({"arm", "gripper"} - self.pending.keys()))
                    raise TimeoutError(f"未收到与观测 {self.current_stamp_ns} 同戳的完整 ROS 指令："
                                       f"缺少 {missing}，校验反馈 {self.errors}")
                if now < next_feedback_at:
                    self.condition.wait(min(deadline, next_feedback_at) - now)
                    continue
                feedback = self.feedback
            # 再发同一物理帧，首次发现话题或接收端错过一帧时仍能开始。
            self._publish_feedback(feedback)
            next_feedback_at = monotonic() + 0.25

    def close(self):
        with self.condition:
            if self.closed:
                return
            self.closed = True
            self.condition.notify_all()
        if self.executor is not None:
            self.executor.shutdown()
        if self.thread is not None:
            self.thread.join()
        if self.node is not None:
            self.node.destroy_node()
        self.context.try_shutdown()
