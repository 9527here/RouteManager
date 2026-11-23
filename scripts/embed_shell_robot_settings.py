"""将已确认的待机姿态、PhysX夹爪联动与相机配置作者化到USD。"""
import math


def author(stage, root_path, home, mimic, cameras, rigs):
    import numpy as np
    from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema, Gf, Sdf
    from scipy.spatial.transform import Rotation
    root=stage.GetPrimAtPath(root_path);assert root
    root.ClearCustomDataByKey('routeManager:symmetricHome:jointPositionsRad')
    prims=list(Usd.PrimRange(root))
    bodies={str(p.GetPath()):p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    joints={p.GetName():p for p in prims if p.IsA(UsdPhysics.Joint)}
    cache=UsdGeom.XformCache();old_world={p:np.asarray(cache.GetLocalToWorldTransform(b)).T for p,b in bodies.items()}
    def frame(pos,q):
        m=np.eye(4);m[:3,3]=np.asarray(pos)
        m[:3,:3]=np.asarray(Gf.Matrix3d(Gf.Quatd(q.GetReal(),Gf.Vec3d(q.GetImaginary())))).T
        return m
    chain=[]
    for name,prim in joints.items():
        joint=UsdPhysics.Joint(prim);a=joint.GetBody0Rel().GetTargets();b=joint.GetBody1Rel().GetTargets()
        kind='angular' if prim.IsA(UsdPhysics.RevoluteJoint) else 'linear' if prim.IsA(UsdPhysics.PrismaticJoint) else None
        value=home.get(name,0.)
        if kind:
            assert name in home,name
            native=math.degrees(value) if kind=='angular' else value
            prim.AddAppliedSchema('PhysicsJointStateAPI:'+kind)
            prim.CreateAttribute('state:'+kind+':physics:position',Sdf.ValueTypeNames.Float).Set(native)
            prim.CreateAttribute('state:'+kind+':physics:velocity',Sdf.ValueTypeNames.Float).Set(0.)
            prim.CreateAttribute('routeManager:homePosition',Sdf.ValueTypeNames.Double,custom=True).Set(value)
            drive=UsdPhysics.DriveAPI(prim,kind)
            if drive:
                drive.GetTargetPositionAttr().Set(native)
                drive.GetTargetVelocityAttr().Set(0.)
        if a and b and str(a[0]) in bodies and str(b[0]) in bodies:
            axis=UsdPhysics.RevoluteJoint(prim).GetAxisAttr().Get() if kind=='angular' else UsdPhysics.PrismaticJoint(prim).GetAxisAttr().Get() if kind else None
            chain.append({'a':str(a[0]),'b':str(b[0]),'T0':frame(joint.GetLocalPos0Attr().Get(),joint.GetLocalRot0Attr().Get()),'T1':frame(joint.GetLocalPos1Attr().Get(),joint.GetLocalRot1Attr().Get()),'kind':kind,'axis':axis,'q':value})
    roots=set(bodies)-{j['b'] for j in chain};assert len(roots)==1
    desired={p:old_world[p] for p in roots};pending=chain.copy()
    while pending:
        ready=[j for j in pending if j['a'] in desired];assert ready,'关节树不连通'
        for joint in ready:
            m=np.eye(4)
            if joint['axis']:
                axis=np.eye(3)['XYZ'.index(joint['axis'])]
                if joint['kind']=='angular':m[:3,:3]=Rotation.from_rotvec(axis*joint['q']).as_matrix()
                else:m[:3,3]=axis*joint['q']
            desired[joint['b']]=desired[joint['a']]@joint['T0']@m@np.linalg.inv(joint['T1']);pending.remove(joint)
    for path,prim in bodies.items():
        parent=str(prim.GetParent().GetPath())
        parent_world=desired[parent] if parent in desired else np.asarray(cache.GetLocalToWorldTransform(prim.GetParent())).T
        local=np.linalg.inv(parent_world)@desired[path]
        xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(Gf.Matrix4d(local.T.tolist()))
        UsdPhysics.RigidBodyAPI(prim).GetVelocityAttr().Set(Gf.Vec3f(0.))
        UsdPhysics.RigidBodyAPI(prim).GetAngularVelocityAttr().Set(Gf.Vec3f(0.))
    constraints=[]
    for name,term in mimic.items():
        if name==term['leader']:continue
        prim=joints[name];leader=joints[term['leader']]
        # 原来的从动位置伺服必须移除，否则它与原生齿轮约束互相顶。
        prim.RemoveAPI(UsdPhysics.DriveAPI,'angular')
        for prop in list(prim.GetProperties()):
            if prop.GetName().startswith(('drive:angular:','newton:mimic')):prim.RemoveProperty(prop.GetName())
        if 'NewtonMimicAPI' in prim.GetAppliedSchemas():prim.RemoveAPI('NewtonMimicAPI')
        axis='rot'+UsdPhysics.RevoluteJoint(prim).GetAxisAttr().Get()
        api=PhysxSchema.PhysxMimicJointAPI.Apply(prim,axis)
        api.CreateReferenceJointRel().SetTargets([leader.GetPath()])
        # PhysX约定 q_follower + gearing*q_leader + offset = 0。
        api.CreateGearingAttr().Set(-float(term['multiplier']));api.CreateOffsetAttr().Set(-float(term.get('offset',0.)))
        api.CreateNaturalFrequencyAttr().Set(0.);api.CreateDampingRatioAttr().Set(0.)
        constraints.append(str(prim.GetPath()))
    roles={'CAM-01':'head_camera','CAM-02':'head_left_camera','CAM-03':'head_right_camera','CAM-04':'head_rear_camera','CAM-05':'chest_camera','CAM-06':'left_hand_camera','CAM-07':'right_hand_camera'}
    for key,record in cameras.items():
        prim=stage.GetPrimAtPath(record['path']);assert prim.IsA(UsdGeom.Camera),record['path']
        xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(Gf.Matrix4d(record['local_matrix_row_major']))
        for field,value in [('role',roles[record['rig']]),('rigId',record['rig']),('stream',record['stream']),('model',record['model'])]:
            prim.CreateAttribute('routeManager:'+field,Sdf.ValueTypeNames.String,custom=True).Set(value)
        w,h=record['preview_resolution_wh']
        prim.CreateAttribute('routeManager:resolution',Sdf.ValueTypeNames.Int2,custom=True).Set(Gf.Vec2i(w,h))
        prim.CreateAttribute('routeManager:calibrated',Sdf.ValueTypeNames.Bool,custom=True).Set(bool(record['optics'].get('measured',False)))
        prim.CreateRelationship('routeManager:mountBody',custom=True).SetTargets([record['parent_body']])
    root.CreateAttribute('routeManager:embeddedSettingsVersion',Sdf.ValueTypeNames.Int,custom=True).Set(1)
    root.CreateAttribute('routeManager:gripperControlMode',Sdf.ValueTypeNames.Token,custom=True).Set('physx_native_mimic')
    root.CreateAttribute('routeManager:cameraRenderPolicy',Sdf.ValueTypeNames.Token,custom=True).Set('on_demand')
    root.CreateAttribute('routeManager:homeJointNames',Sdf.ValueTypeNames.TokenArray,custom=True).Set(list(home))
    root.CreateAttribute('routeManager:homeJointPositions',Sdf.ValueTypeNames.DoubleArray,custom=True).Set(list(home.values()))
    root.CreateRelationship('routeManager:cameras',custom=True).SetTargets([r['path'] for r in cameras.values()])
    root.CreateRelationship('routeManager:gripperLeaders',custom=True).SetTargets([joints[n].GetPath() for n in sorted({t['leader'] for t in mimic.values()})])
    return {'home_joint_count':len(home),'native_mimic_constraints':len(constraints),'camera_prims':len(cameras),'logical_camera_rigs':len(rigs),'requires_external_json':False,'render_policy':'on_demand','scope':'USD原生默认状态/物理约束/相机及类型化元数据；仅PhysX6.2已验'}
