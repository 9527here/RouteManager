"""统一接口的纯数据校验，所有校验先于驱动写入。"""

import math
import random
import secrets

MAX_SEED = 2**53 - 1
CABINET_TYPE = "original_power_cabinet"
D3_TYPE = "GGD_D3"
ROLES = {
    "head_camera": "head",
    "head_left_camera": "left",
    "head_right_camera": "right",
    "head_rear_camera": "rear",
    "chest_camera": "chest",
    "left_hand_camera": "left_wrist",
    "right_hand_camera": "right_wrist",
}
DEPTH = {"head", "chest", "left_wrist", "right_wrist"}
MODULES = ("front_left", "front_right", "rear_left", "rear_right")
STEER = tuple("caster_" + s + "_joint" for s in MODULES)
WHEELS = tuple(s + "_wheel_joint" for s in MODULES)
HEAD = ("head_yaw_joint", "head_pitch_joint")
LIFT = ("lift_joint",)
RIGHT = tuple(f"right_arm_{i}_joint" for i in range(1, 7))
LEFT = tuple(f"left_arm_{i}_joint" for i in range(1, 7))
GROUPS = {
    "chassis": STEER + WHEELS,
    "lift": LIFT,
    "head": HEAD,
    "arm": RIGHT,
    "gripper": ("right_gripper_joint",),
    "left_arm": LEFT,
    "left_gripper": ("left_gripper_joint",),
}
ARM_COMMAND_TOPICS = {
    "arm": "/rm65_robot/sim/right_arm/control/joint_states",
    "gripper": "/rm65_robot/sim/right_arm/control/gripper",
    "left_arm": "/rm65_robot/sim/left_arm/control/joint_states",
    "left_gripper": "/rm65_robot/sim/left_arm/control/gripper",
}


def fields(value, allowed, required=()):
    if (
        not isinstance(value, dict)
        or set(value) - set(allowed)
        or not set(required) <= set(value)
    ):
        raise ValueError(f"字段必须来自 {sorted(allowed)}，必填 {sorted(required)}")
    return value


def vector(values, size):
    if (
        not isinstance(values, (list, tuple))
        or len(values) != size
        or not all(type(v) in (int, float) for v in values)
    ):
        raise ValueError(f"需要 {size} 个有限数")
    try:
        result = list(map(float, values))
    except OverflowError as exc:
        raise ValueError("数值超过浮点可表示范围") from exc
    if not all(map(math.isfinite, result)):
        raise ValueError(f"需要 {size} 个有限数")
    return result


def pose(value):
    fields(value, ("position", "orientation"), ("position", "orientation"))
    p, q = vector(value["position"], 3), vector(value["orientation"], 4)
    if abs(math.hypot(*q) - 1.0) > 1e-5:
        raise ValueError("orientation 应为单位四元数 xyzw")
    return {"position": p, "orientation": q}


def layout(value):
    fields(
        value,
        ("scene_version", "frame_id", "devices"),
        ("scene_version", "frame_id", "devices"),
    )
    if (
        value["frame_id"] != "map"
        or not isinstance(value["scene_version"], str)
        or not value["scene_version"]
    ):
        raise ValueError("场景需要 scene_version 和 map 坐标系")
    if not isinstance(value["devices"], list):
        raise TypeError("devices 应为数组")
    ids, devices = set(), []
    for item in value["devices"]:
        fields(item, ("id", "type", "pose"), ("id", "type", "pose"))
        key = item["id"]
        if not isinstance(key, str) or not key.strip() or "/" in key or key in ids:
            raise ValueError(f"设备 ID 为空、重复或含路径分隔符 {key!r}")
        if item["type"] not in (CABINET_TYPE, D3_TYPE):
            raise ValueError(f"未登记的柜型 {item['type']}")
        devices.append({"id": key, "type": item["type"], "pose": pose(item["pose"])})
        ids.add(key)
    return {**value, "devices": devices}


def reset_plan(value, devices, starts):
    fields(value, ("seed", "robot_pose", "object_states"))
    seed = value.get("seed", -1)
    if type(seed) is not int or not -1 <= seed <= MAX_SEED:
        raise ValueError("seed 应为 -1 或 0 至 2^53-1 的整数")
    if seed == -1:
        seed = secrets.randbelow(MAX_SEED + 1)
    rng = random.Random(seed)
    start = rng.choice(starts)
    if value.get("robot_pose") is not None:
        start = pose(value["robot_pose"])
    lights = {key + "/btn_05": bool(rng.getrandbits(1)) for key in sorted(devices)}
    overrides = fields(value.get("object_states", {}), lights)
    for key, state in overrides.items():
        fields(state, ("lit",))
        if "lit" in state:
            if type(state["lit"]) is not bool:
                raise ValueError(f"{key}.lit 必须是布尔值")
            lights[key] = state["lit"]
    return seed, start, lights


def trajectory(group, msg, bounds, speed_limits):
    names = list(msg.joint_names)
    if (
        len(msg.points) != 1
        or msg.header.frame_id
        or not names
        or len(names) != len(set(names))
    ):
        raise ValueError("需要一个即时点、空 frame_id 和不重复的关节名")
    p = msg.points[0]
    if (
        p.accelerations
        or p.effort
        or p.time_from_start.sec
        or p.time_from_start.nanosec
    ):
        raise ValueError("即时点的加速度、力及执行延时应为空或零")
    if set(names) - set(GROUPS[group]) or (
        group != "head" and set(names) != set(GROUPS[group])
    ):
        raise ValueError(f"{group} 关节名不匹配")
    positions = vector(list(p.positions), len(names))
    speeds = vector(list(p.velocities), len(names) if group == "chassis" else 0)
    target, velocity = {}, {}
    for i, name in enumerate(names):
        if name in WHEELS:
            if positions[i] != 0 or abs(speeds[i]) > speed_limits[name]:
                raise ValueError(f"{name} 轮速越限或位置槽非零")
            velocity[name] = speeds[i]
        else:
            if (speeds and speeds[i] != 0) or not bounds[name][0] <= positions[
                i
            ] <= bounds[name][1]:
                raise ValueError(f"{name} 位置越限或速度槽非零")
            target[name] = positions[i]
    return target, velocity


def stamp(ns):
    seconds, nanos = divmod(int(ns), 1_000_000_000)
    return {"sec": seconds, "nanosec": nanos}


def select(snapshot, ids):
    if not ids:
        return snapshot
    known = {o["id"] for o in snapshot["objects"]}
    if set(ids) - known:
        raise ValueError("未知对象 ID " + repr(sorted(set(ids) - known)))
    selected = {
        o["id"] for o in snapshot["objects"] if o["id"] in ids or o["parent_id"] in ids
    }
    return {
        **snapshot,
        "objects": [o for o in snapshot["objects"] if o["id"] in selected],
        "events": [e for e in snapshot["events"] if e["object_id"] in selected],
    }


def lidar_profile(data):
    keys = (
        "source",
        "mount_to_measurement",
        "azimuth_deg",
        "elevation_deg",
        "min_range_m",
        "max_range_m",
    )
    fields(data, keys, keys)
    poses = fields(data["mount_to_measurement"], ("front", "rear"), ("front", "rear"))
    for p in poses.values():
        pose(p)
    a, b, step = vector(data["azimuth_deg"], 3)
    el = data["elevation_deg"]
    if not isinstance(el, list) or not el:
        raise ValueError("雷达需要至少一条俯仰扫描线")
    elev = vector(el, len(el))
    near, far = vector([data["min_range_m"], data["max_range_m"]], 2)
    if not (
        -180 <= a < b <= 180
        and step > 0
        and min(elev) >= -90
        and max(elev) <= 90
        and 0 <= near < far
    ):
        raise ValueError("雷达波束范围或角步长无效")
    return data
