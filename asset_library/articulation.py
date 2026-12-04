"""把 USD 关节拓扑和物理坐标映射到网页预览的 GLB 节点。"""
import argparse
from collections import defaultdict, deque
import json
import math
import struct

import numpy as np

RIG_VERSION = 3
AXES = dict(zip("XYZ", np.eye(3)))
MOVABLE = {"PhysicsRevoluteJoint": "revolute", "PhysicsPrismaticJoint": "prismatic"}
Z_TO_Y = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])


def glb_mesh_names(path):
    with open(path, "rb") as stream:
        magic, version, _, size, kind = struct.unpack("<4sIII4s", stream.read(20))
        if magic != b"glTF" or version != 2 or kind != b"JSON" or size > 32 * 1024 * 1024:
            raise ValueError("无法读取网页模型的节点索引")
        document = json.loads(stream.read(size))
    return {index: node["name"] for index, node in enumerate(document.get("nodes", []))
            if "mesh" in node and node.get("name", "").startswith("/")}


def nearest_body(stage, path):
    from pxr import UsdPhysics
    prim = stage.GetPrimAtPath(path)
    while prim and not prim.IsPseudoRoot():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return str(prim.GetPath())
        prim = prim.GetParent()
    return None


def proper_rotation(matrix):
    left, _, right = np.linalg.svd(matrix)
    if np.linalg.det(left @ right) < 0:
        left[:, -1] *= -1
    return left @ right


def world_frame(stage, cache, joint, body, side):
    from pxr import Gf
    local_pos = (joint.GetLocalPos0Attr() if side == 0 else joint.GetLocalPos1Attr()).Get()
    local_rot = (joint.GetLocalRot0Attr() if side == 0 else joint.GetLocalRot1Attr()).Get()
    frame = np.eye(4)
    if body:
        frame = np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(body))).T
    # 以刚体的世界变换解释关节局部位置和旋转，去掉比例对旋转轴的影响。
    q = Gf.Quatd(float(local_rot.GetReal()), Gf.Vec3d(*local_rot.GetImaginary()))
    rotation = np.asarray(Gf.Matrix3d().SetRotate(q)).T
    position = (frame @ [*local_pos, 1.0])[:3]
    return position, proper_rotation(frame[:3, :3]) @ rotation


def bounded(value, scale=1.0):
    return value * scale if value is not None and math.isfinite(value) else None


def joint_record(stage, cache, prim, scope, meters, basis):
    from pxr import UsdPhysics
    joint = UsdPhysics.Joint(prim)
    targets = [(relationship.GetTargets() or [None])[0]
               for relationship in (joint.GetBody0Rel(), joint.GetBody1Rel())]
    bodies = [nearest_body(stage, target) if target else None for target in targets]
    if all(body is None for body in bodies):
        return None
    if any(body and body not in scope for body in bodies):
        # 场景对机器人的外部固定约束不会进入单资产预览。
        return None
    frames = [world_frame(stage, cache, joint, body, i) for i, body in enumerate(bodies)]
    type_name = prim.GetTypeName()
    axis_name = str(prim.GetAttribute("physics:axis").Get() or "X")
    axis = AXES.get(axis_name, AXES["X"])
    p0, r0 = frames[0]
    p1, r1 = frames[1]
    kind = MOVABLE.get(type_name, type_name.removeprefix("Physics").removesuffix("Joint").lower())
    if kind == "prismatic":
        rest = float(axis @ (r0.T @ (p1 - p0))) * meters
    elif kind == "revolute":
        orthogonal = np.roll(axis, 1)
        tangent = np.cross(axis, orthogonal)
        projection = r0.T @ r1 @ orthogonal
        rest = math.degrees(math.atan2(tangent @ projection, orthogonal @ projection))
    else:
        rest = 0.0
    scale = meters if kind == "prismatic" else 1.0
    lower = bounded(prim.GetAttribute("physics:lowerLimit").Get(), scale)
    upper = bounded(prim.GetAttribute("physics:upperLimit").Get(), scale)
    return dict(
        path=str(prim.GetPath()), name=prim.GetName(), kind=kind, bodies=bodies, axis_name=axis_name,
        pivot=(basis @ p0 * meters).tolist(), axis=(basis @ r0 @ axis).tolist(),
        rest=rest, lower=lower, upper=upper, anchor1=(basis @ p1 * meters).tolist(),
        enabled=joint.GetJointEnabledAttr().Get() is not False,
        closed_loop=bool(joint.GetExcludeFromArticulationAttr().Get()),
    )


def spanning_forest(bodies, joints):
    """使用原有约束选择父子关系。闭环只显示，避免同一刚体被移动两次。"""
    union = {body: body for body in [None, *bodies]}

    def component(body):
        while union[body] != body:
            union[body] = union[union[body]]
            body = union[body]
        return body

    adjacency = defaultdict(list)
    authored_children = set()
    for index, joint in enumerate(joints):
        if not joint["enabled"] or joint["closed_loop"]:
            continue
        first, second = joint["bodies"]
        if component(first) == component(second):
            joint["closed_loop"] = True
            continue
        union[component(second)] = component(first)
        adjacency[first].append((second, index, 1))
        adjacency[second].append((first, index, -1))
        authored_children.add(second)
    starts = [None, *sorted(bodies, key=lambda key: (key in authored_children, key.count("/"), key))]
    seen = set()
    forest = []
    for root in starts:
        if root in seen:
            continue
        seen.add(root)
        queue = deque([root])
        while queue:
            parent = queue.popleft()
            for child, index, sign in adjacency[parent]:
                if child in seen:
                    continue
                seen.add(child)
                queue.append(child)
                forest.append(dict(parent=parent, child=child, joint=index, sign=sign))
    return forest


def read_rig(source, model_path, root_path=None):
    from pxr import Usd, UsdGeom, UsdPhysics
    from .usd_details import joint_details, mass_details
    from .gripper_controls import bind_grippers
    stage = Usd.Stage.Open(str(source))
    if not stage:
        raise ValueError("无法读取 USD 关节")
    root = stage.GetPrimAtPath(root_path) if root_path else None
    prims = list(Usd.PrimRange(root, Usd.TraverseInstanceProxies()) if root else stage.Traverse(Usd.TraverseInstanceProxies()))
    body_names = {str(prim.GetPath()) for prim in prims if prim.HasAPI(UsdPhysics.RigidBodyAPI)}
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    if not math.isfinite(meters) or meters <= 0:
        raise ValueError("USD 长度单位无效")
    basis = Z_TO_Y if UsdGeom.GetStageUpAxis(stage) == "Z" else np.eye(3)
    cache = UsdGeom.XformCache()
    kilograms = UsdPhysics.GetStageKilogramsPerUnit(stage)
    joints = []
    for prim in prims:
        if not prim.IsA(UsdPhysics.Joint):
            continue
        joint = joint_record(stage, cache, prim, body_names, meters, basis)
        if joint is not None:
            joint["drives"] = joint_details(prim, meters)["drives"]
            joints.append(joint)
    mesh_groups = defaultdict(list)
    for index, name in glb_mesh_names(model_path).items():
        body = nearest_body(stage, name)
        if body in body_names:
            mesh_groups[body].append(index)
    forest = spanning_forest(body_names, joints)
    visible = set(mesh_groups)
    for edge in reversed(forest):
        joint = joints[edge["joint"]]
        prim = stage.GetPrimAtPath(edge["child"])
        joint["child_mass_kg"] = mass_details(prim, meters, kilograms)["mass_kg"]
        if edge["child"] in visible:
            visible.add(edge["parent"])
            travel = joint["upper"] is None or joint["lower"] is None or joint["upper"] > joint["lower"]
            joint["movable"] = joint["kind"] in MOVABLE.values() and travel
    # 被接受的种类、限位及可见后代决定该关节能否提供有意义的预览。
    for joint in joints:
        joint.setdefault("movable", False)
    bind_grippers(stage, joints, forest)
    for joint in joints:
        if not joint["closed_loop"]:
            joint.pop("anchor1")
    colliders = sum(1 for prim in prims if prim.HasAPI(UsdPhysics.CollisionAPI)
                    and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is not False)
    return dict(version=RIG_VERSION, joints=joints, edges=forest, meshes=dict(mesh_groups),
                body_count=len(body_names), collision_count=colliders,
                meters_per_unit=meters, kilograms_per_unit=kilograms)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("model")
    parser.add_argument("--root")
    options = parser.parse_args()
    print(json.dumps(read_rig(options.source, options.model, options.root), ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
