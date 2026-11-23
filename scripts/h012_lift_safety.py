"""H012升降防越程：正向向下；按当前CAD导轨包络暂定0～480mm向上。"""

LIFT_LIMITS_M = (-0.48, 0.0)


def apply(stage):
    from pxr import Usd,UsdGeom,UsdPhysics,Sdf,Gf
    import numpy as np
    root=stage.GetDefaultPrim()
    prim=next(p for p in Usd.PrimRange(root) if p.GetName()=='lift_joint' and p.IsA(UsdPhysics.PrismaticJoint))
    joint=UsdPhysics.PrismaticJoint(prim)
    q=joint.GetLocalRot0Attr().Get();R=np.asarray(Gf.Matrix3d(Gf.Quatd(q.GetReal(),Gf.Vec3d(q.GetImaginary())))).T
    assert joint.GetAxisAttr().Get()=='Z' and np.allclose(R@np.array([0,0,1]),[0,0,-1])
    old=[joint.GetLowerLimitAttr().Get(),joint.GetUpperLimitAttr().Get()]
    old_q=float(prim.GetAttribute('state:linear:physics:position').Get())
    assert abs(old_q)<.002,'只允许从已验的当前最低姿态修复，不用这个函数恢复任意掉落姿态'
    joint.GetLowerLimitAttr().Set(LIFT_LIMITS_M[0]);joint.GetUpperLimitAttr().Set(LIFT_LIMITS_M[1])
    # 捕获姿态有约0.459mm重力沉降，投影回CAD零位以保证默认位置在限位内。
    child=stage.GetPrimAtPath(joint.GetBody1Rel().GetTargets()[0]);xf=UsdGeom.Xformable(child);local=xf.GetLocalTransformation()
    local.SetTranslateOnly(local.ExtractTranslation()+Gf.Vec3d(0,0,old_q));xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(local)
    for name in ['state:linear:physics:position','state:linear:physics:velocity','drive:linear:physics:targetPosition','drive:linear:physics:targetVelocity','routeManager:homePosition']:
        prim.GetAttribute(name).Set(0.)
    names=list(root.GetAttribute('routeManager:homeJointNames').Get());positions=list(root.GetAttribute('routeManager:homeJointPositions').Get());positions[names.index('lift_joint')]=0.;root.GetAttribute('routeManager:homeJointPositions').Set(positions)
    source='正向向下；禁止低于当前CAD零位，向上暂限480mm；按导轨/升降座包络和当前收臂姿态防碰核对，非真机厂家额定行程'
    prim.CreateAttribute('routeManager:positionLimitSource',Sdf.ValueTypeNames.String,custom=True).Set(source)
    root.CreateAttribute('routeManager:liftSafetyPolicy',Sdf.ValueTypeNames.String,custom=True).Set(source)
    root.CreateAttribute('routeManager:deliveryRevision',Sdf.ValueTypeNames.String,custom=True).Set('2026-11-13 升降限位修正版')
    root.GetAttribute('routeManager:positionLimitAudit').Set('双臂官方角度；躯干禁后仰；头部保守防碰；lift=-0.48..0米，正向向下，非真机额定行程；其它CAD值未按真机核定')
    return {'joint':'lift_joint','old_limits_m':old,'limits_m':list(LIFT_LIMITS_M),'axis_world':[0,0,-1],'default_q_m':0.,'default_pose_upward_projection_m':old_q,'hardware_stroke_confirmed':False}
