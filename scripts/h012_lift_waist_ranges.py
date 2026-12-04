"""对 H012 整机交付副本应用真机升降、腰部前俯约定。由 Isaac Sim 启动后调用。"""

from pathlib import Path


def apply_hardware_ranges(package):
    from pxr import Gf, Usd, UsdGeom

    package = Path(package)
    specs = (
        ("lift_joint", "linear", "Z", 0.65, "最低位 0 m，向上为正，最高 0.65 m"),
        ("torso_pitch_joint", "angular", "Y", 90.0, "直立 0°，向前弯腰为正，最高 90°"),
    )
    source = "用户于 2026-12-04 确认真机范围和零位方向"
    for filename, root_path in (
        ("components/body.usd", "/H012Body"),
        ("humanoid_robot.usd", "/World/H012Mobile"),
    ):
        stage = Usd.Stage.Open(str(package / filename))
        root = stage.GetPrimAtPath(root_path)
        names = list(root.GetAttribute("routeManager:homeJointNames").Get())
        home = root.GetAttribute("routeManager:homeJointPositions").Get()
        for name, channel, axis, upper, description in specs:
            joint = stage.GetPrimAtPath(root_path + "/Physics/" + name)
            assert joint.GetAttribute("physics:axis").Get() == axis
            if filename == "components/body.usd":
                # R4 两端关节系都有绕 X 的 180° 旋转。两端一同复原，保留锚点和零位。
                for end in (0, 1):
                    frame = joint.GetAttribute("physics:localRot" + str(end))
                    rotation = frame.Get()
                    if abs(rotation.GetReal()) < 1e-6 and abs(abs(rotation.GetImaginary()[0]) - 1) < 1e-6:
                        frame.Set(Gf.Quatf(1))
                    elif abs(abs(rotation.GetReal()) - 1) > 1e-6:
                        raise ValueError(f"{frame.GetPath()} 与已核对的关节系不符")
                joint.GetAttribute("physics:lowerLimit").Set(0.)
                joint.GetAttribute("physics:upperLimit").Set(upper)
                for attr in (
                    f"drive:{channel}:physics:targetPosition", f"drive:{channel}:physics:targetVelocity",
                    f"state:{channel}:physics:position", f"state:{channel}:physics:velocity",
                    "routeManager:homePosition",
                ):
                    joint.GetAttribute(attr).Set(0.)
                joint.GetAttribute("routeManager:positionLimitSource").Set(f"{source}。{description}。")
                if name == "torso_pitch_joint":
                    torso = stage.GetPrimAtPath(joint.GetRelationship("physics:body1").GetTargets()[0])
                    ops = UsdGeom.Xformable(torso).GetOrderedXformOps()
                    assert len(ops) == 1 and ops[0].GetOpType() == UsdGeom.XformOp.TypeTransform
                    rest = ops[0].Get()
                    assert abs(rest.ExtractRotation().GetAngle()) < 0.001
                    ops[0].Set(Gf.Matrix4d(1).SetTranslate(rest.ExtractTranslation()))
            assert abs(joint.GetAttribute("physics:upperLimit").Get() - upper) < 1e-6
            home[names.index(name)] = 0.
        root.GetAttribute("routeManager:homeJointPositions").Set(home)
        root.GetAttribute("routeManager:liftSafetyPolicy").Set(f"{source}。{specs[0][-1]}。")
        root.GetAttribute("routeManager:positionLimitAudit").Set(
            "升降和腰部按 2026-12-04 用户确认的真机范围；双臂采用官方限位，头部沿用防碰限位。"
        )
        root.GetAttribute("routeManager:deliveryRevision").Set("2026-12-04 R5 真机升降与腰部俯仰")
        stage.GetRootLayer().Save()
