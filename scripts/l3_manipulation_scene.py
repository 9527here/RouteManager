"""旋钮和压板的固定底盘真实接触验证场景；模式切换为显式初始化。"""
from pathlib import Path

def build(output,device="object_3"):
    from pxr import Usd,UsdPhysics,Gf
    from l3_grasp_geometry import install_selector_collision
    out=Path(output);target=out/('l3_manipulation_reported_'+device+'.usdc')
    if target.exists():return target
    source=Usd.Stage.Open(str(out/'mobile.usdc'));source.Flatten().Export(str(target))
    stage=Usd.Stage.Open(str(target))
    for prim in Usd.PrimRange(stage.GetPrimAtPath('/humanoid')):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    joint=UsdPhysics.FixedJoint(stage.GetPrimAtPath('/humanoid/BenchWorldFixedJoint'))
    if device not in ('object_3','object_14'):raise ValueError('尚未建立该资产的接触台架')
    y=6.3394273 if device=='object_3' else 6.1394273
    joint.CreateJointEnabledAttr(True);joint.CreateLocalPos0Attr(Gf.Vec3f(2.32280795,y,.32948))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0));joint.CreateLocalRot0Attr(Gf.Quatf(1.));joint.CreateLocalRot1Attr(Gf.Quatf(1.))
    UsdPhysics.ArticulationRootAPI.Apply(joint.GetPrim())
    install_selector_collision(stage,'/World/L3Station/Controls/object_3')
    from pxr import PhysxSchema
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI)and('right_gripper'in str(prim.GetPath())or'/World/L3Station/Controls/'in str(prim.GetPath())):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
    stage.GetRootLayer().Save()
    return target
