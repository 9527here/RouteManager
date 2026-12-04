"""从 USD 的 mimic 和闭环连杆生成每只夹爪的一个网页运动学输入。"""
from collections import defaultdict
import re

import numpy as np


def hand_side(name):
    match = re.search(r"^(left|right)_(?:gripper_|arm_(?:6_)?to_gripper_)|^idx\d+_gripper_([lr])_", name)
    if match:
        return match[1] or {"l": "left", "r": "right"}[match[2]]
    return None


def mimic_reference(prim, legacy):
    # usd-core 没有 PhysX schema 插件。GetPrimTypeInfo 保留组合后的 API 列表，
    # 可排除已移除约束但仍保留旧属性和关系的 CTAG 被动闭环关节。
    for schema in prim.GetPrimTypeInfo().GetAppliedAPISchemas():
        if schema.startswith("PhysxMimicJointAPI:"):
            prefix = "physxMimicJoint:" + schema.split(":")[1]
            targets = prim.GetRelationship(prefix + ":referenceJoint").GetTargets()
            if targets:
                gearing = prim.GetAttribute(prefix + ":gearing").Get()
                return str(targets[0]), -(1.0 if gearing is None else float(gearing))
    if legacy:
        # 旧 CTAG 运行包保留了 URDF 导入器写下的 Newton 线性倍率供软件 mimic 用。
        targets = prim.GetRelationship("newton:mimicJoint").GetTargets()
        if targets:
            coef = prim.GetAttribute("newton:mimicCoef1").Get()
            return str(targets[0]), 1.0 if coef is None else float(coef)
    return None


def close_linkage(joints, incoming, members, leader, ratios, closure):
    """按 USD 两端铰点重合条件，沿主动轴行程采样被动角。仅离线求解。"""
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation

    def chain(body):
        branch = []
        while body in incoming:
            edge = incoming[body]
            i = edge["joint"]
            if i not in members:
                break
            if joints[i]["movable"]:
                branch.append((i, edge["sign"]))
            body = edge["parent"]
        return branch[::-1]

    branches = [chain(body) for body in closure["bodies"]]
    free = sorted({i for branch in branches for i, _ in branch if i not in ratios})
    if not free or any(joints[i]["kind"] != "revolute" for branch in branches for i, _ in branch):
        return
    master = joints[leader]
    if master["lower"] is None or master["upper"] is None:
        return
    anchors = [np.array(closure[key]) for key in ("pivot", "anchor1")]
    order = {i: k for k, i in enumerate(free)}
    # 角度在优化器内使用弧度。树中的枢轴、轴向及端点统一在同一米制坐标系。
    axes = {i: np.array(joints[i]["axis"]) for branch in branches for i, _ in branch}
    pivots = {i: np.array(joints[i]["pivot"]) for i in axes}
    limits = np.array([[joints[i]["lower"] if joints[i]["lower"] is not None else -360,
                        joints[i]["upper"] if joints[i]["upper"] is not None else 360] for i in free])
    rests = np.array([joints[i]["rest"] for i in free])
    bounds = np.radians((limits - rests[:, None]).T)

    def endpoint(branch, anchor, angles, master_delta):
        position = anchor.copy()
        for i, sign in reversed(branch):
            amount = angles[order[i]] if i in order else ratios[i] * master_delta
            rotation = Rotation.from_rotvec(axes[i] * sign * amount)
            position = pivots[i] + rotation.apply(position - pivots[i])
        return position

    rest = master["rest"]
    samples = np.unique(np.r_[np.linspace(master["lower"], master["upper"], 33), rest])
    positions = np.zeros((len(samples), len(free)))
    middle = int(np.searchsorted(samples, rest))
    for direction in (-1, 1):
        previous = np.zeros(len(free))
        for k in range(middle + direction, -1 if direction < 0 else len(samples), direction):
            delta = np.radians(samples[k] - rest)

            def residual(x):
                a, b = [endpoint(branch, anchor, x, delta) for branch, anchor in zip(branches, anchors)]
                # 保持源姿态的装配点偏差，并在欠约束时优先选择邻近姿态。
                return np.r_[a - b - (anchors[0] - anchors[1]), 1e-5 * (x - previous)]

            seed = np.clip(previous, bounds[0] + 1e-6, bounds[1] - 1e-6)
            previous = least_squares(residual, seed, bounds=bounds, gtol=1e-13, ftol=1e-12,
                                     xtol=1e-12, max_nfev=90).x
            positions[k] = previous
    for col, i in enumerate(free):
        joints[i]["gripper_curve"] = np.column_stack((samples, rests[col] + np.degrees(positions[:, col]))).tolist()


def bind_grippers(stage, joints, forest):
    incoming = {e["child"]: e for e in forest}
    hands = defaultdict(list)
    for i, joint in enumerate(joints):
        side = hand_side(joint["name"])
        if side:
            hands[side].append(i)
    for side, members in hands.items():
        indices = {joints[i]["path"]: i for i in members}
        names = {joints[i]["name"] for i in members}
        legacy = side + "_gripper_right_2_joint" in names and side + "_gripper_joint" not in names
        links = {}
        for i in members:
            ref = mimic_reference(stage.GetPrimAtPath(joints[i]["path"]), legacy)
            if ref and ref[0] in indices:
                links[i] = indices[ref[0]], ref[1]
        roots = {parent for parent, _ in links.values()} - links.keys()
        if len(roots) != 1:
            continue
        leader = roots.pop()
        ratios = {leader: 1.0}
        for i in links:
            parent, factor = i, 1.0
            seen = set()
            while parent in links and parent not in seen:
                seen.add(parent)
                parent, scale = links[parent]
                factor *= scale
            if parent == leader:
                joints[i]["gripper_ratio"] = ratios[i] = factor
        joints[leader]["gripper_side"] = side
        for i in members:
            joint = joints[i]
            joint["gripper_control"] = leader
            if joint["closed_loop"] and joint["enabled"] and joints[leader]["movable"]:
                close_linkage(joints, incoming, members, leader, ratios, joint)
