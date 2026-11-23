"""从当前H012装配提取单臂、夹爪和腕相机，导出无外部引用的独立USD。"""
import argparse
import hashlib
import json
from pathlib import Path
import traceback


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    work=a.output.parent/'work';work.mkdir(exist_ok=True)
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,
                       'disable_viewport_updates':True,
                       'extra_args':['--/app/renderer/enabled=false']})
    try:
        build(a,work)
    except Exception:
        (work/'build_failure.txt').write_text(traceback.format_exc());raise
    finally:
        app.close()


def build(a,work):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from pxr import Usd,UsdGeom,UsdPhysics,UsdLux,UsdUtils,PhysxSchema,Sdf,Gf
    from usd.schema.isaac.robot_schema import ApplyRobotAPI,ApplyJointAPI,Attributes,Relations

    original_hash=hashlib.sha256(a.source.read_bytes()).hexdigest()
    source=Usd.Stage.Open(str(a.source.resolve()))
    flat=source.Flatten();src=Usd.Stage.Open(flat)
    original_root=next(p for p in src.Traverse() if p.HasAttribute('routeManager:homeJointNames'))
    home=dict(zip(original_root.GetAttribute('routeManager:homeJointNames').Get(),
                  original_root.GetAttribute('routeManager:homeJointPositions').Get()))
    all_bodies={p.GetName():p for p in src.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    all_joints={p.GetName():p for p in src.Traverse() if p.IsA(UsdPhysics.Joint)}
    report={'status':'building','source_sha256':original_hash,'models':{}}
    for side in ['right','left']:
        name='rm65_'+side+'_arm_gripper';path=a.output/(name+'.usd')
        assert not path.exists(),path
        s=Usd.Stage.CreateNew(str(path));rp='/'+name
        root=UsdGeom.Xform.Define(s,rp).GetPrim();s.SetDefaultPrim(root)
        UsdGeom.SetStageMetersPerUnit(s,1.);UsdGeom.SetStageUpAxis(s,'Z');s.SetMetadata('kilogramsPerUnit',1.)
        s.SetTimeCodesPerSecond(60.);s.SetStartTimeCode(0.);s.SetEndTimeCode(360000.)
        UsdGeom.Xform.Define(s,rp+'/Geometry');UsdGeom.Scope.Define(s,rp+'/Physics')
        oldbase=all_bodies[side+'_arm_base_link'];oldpath=oldbase.GetPath()
        basepath=Sdf.Path(rp+'/Geometry/'+side+'_arm_base_link')
        assert Sdf.CopySpec(flat,oldpath,s.GetRootLayer(),basepath)
        base=s.GetPrimAtPath(basepath)
        # 去掉胸部平移，保留当前安装朝向与所有链内局部变换、默认关节角。
        transform=np.asarray(UsdGeom.Xformable(oldbase).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
        transform[:3,3]=0.
        xf=UsdGeom.Xformable(base);xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(Gf.Matrix4d(transform.T.tolist()))
        oldattach=all_joints[side+'_arm_to_gripper_joint'];attachpath=Sdf.Path(rp+'/Physics/'+side+'_arm_to_gripper_joint')
        assert Sdf.CopySpec(flat,oldattach.GetPath(),s.GetRootLayer(),attachpath)
        mapping={str(oldpath):str(basepath),str(oldattach.GetPath()):str(attachpath)}
        def remap(value):
            text=str(value)
            for old,new in sorted(mapping.items(),key=lambda row:len(row[0]),reverse=True):
                if text==old or text.startswith(old+'/') or text.startswith(old+'.'):return new+text[len(old):]
            return text
        pruned=[]
        for prim in s.TraverseAll():
            for attr in prim.GetAttributes():
                if attr.GetConnections():attr.SetConnections([Sdf.Path(remap(t)) for t in attr.GetConnections()])
                if not attr.HasAuthoredValueOpinion():continue
                value=attr.Get();typ=str(attr.GetTypeName())
                if typ in ['string','token'] and isinstance(value,str) and remap(value)!=value:attr.Set(remap(value))
                elif typ in ['string[]','token[]'] and value is not None:
                    vals=[remap(v) for v in value]
                    if vals!=list(value):attr.Set(vals)
            for rel in prim.GetRelationships():
                targets=[Sdf.Path(remap(t)) for t in rel.GetTargets()]
                missing=[t for t in targets if not s.GetPrimAtPath(t.GetPrimPath())]
                if missing:
                    assert rel.GetName() in ['physics:filteredPairs','physics:simulationOwner','proxyPrim'],(rel.GetPath(),missing)
                    pruned.extend(str(t) for t in missing)
                    targets=[t for t in targets if t not in missing]
                rel.SetTargets(targets)
        fixed=UsdPhysics.FixedJoint.Define(s,rp+'/Physics/'+side+'_fixed_base_joint')
        # 单臂固定到世界时，根API放在世界固定关节；否则会成为带外部约束的浮动树。
        UsdPhysics.ArticulationRootAPI.Apply(fixed.GetPrim())
        # 根树在创建前配置；不在运行期补API、改驱动或重新估算惯量。
        api=PhysxSchema.PhysxArticulationAPI.Apply(fixed.GetPrim())
        for p in src.Traverse():
            if p.HasAPI(PhysxSchema.PhysxArticulationAPI):
                for attr in p.GetAttributes():
                    if attr.GetName().startswith('physxArticulation:') and attr.HasAuthoredValueOpinion():
                        fixed.GetPrim().CreateAttribute(attr.GetName(),attr.GetTypeName(),custom=attr.IsCustom()).Set(attr.Get())
        fixed.CreateBody1Rel().SetTargets([basepath]);fixed.CreateLocalPos0Attr(Gf.Vec3f(0.))
        q=Rotation.from_matrix(transform[:3,:3]).as_quat()
        fixed.CreateLocalRot0Attr(Gf.Quatf(q[3],Gf.Vec3f(*q[:3])));fixed.CreateLocalPos1Attr(Gf.Vec3f(0.));fixed.CreateLocalRot1Attr(Gf.Quatf(1.))
        ApplyJointAPI(fixed.GetPrim())
        ApplyRobotAPI(root);root.GetAttribute(Attributes.ROBOT_TYPE.name).Set('Manipulator')
        bodies=[p for p in s.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        joints=[p for p in s.Traverse() if p.IsA(UsdPhysics.Joint)]
        root.CreateRelationship(Relations.ROBOT_LINKS.name,custom=True).SetTargets([p.GetPath() for p in bodies])
        root.CreateRelationship(Relations.ROBOT_JOINTS.name,custom=True).SetTargets([p.GetPath() for p in joints])
        dof_joints=[p for p in joints if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)]
        names=[p.GetName() for p in dof_joints]
        root.CreateAttribute('routeManager:homeJointNames',Sdf.ValueTypeNames.TokenArray,custom=True).Set(names)
        root.CreateAttribute('routeManager:homeJointPositions',Sdf.ValueTypeNames.DoubleArray,custom=True).Set([home[n] for n in names])
        for key,value in {'assembly:sourceModel':'RM65-6FB-V','assembly:reportedHardwareModel':'RM65-6F-V / third-generation controller',
                          'assembly:hardwareVariantStatus':'exact hardware variant pending; see README',
                          'assembly:sourceSha256':original_hash,
                          'assembly:scope':'single arm, CTAG2F120, custom wrist housing and D435; no ROS graph',
                          'assembly:baseFrame':'fixed at world origin; source mount rotation retained; source chest translation removed'}.items():
            root.CreateAttribute(key,Sdf.ValueTypeNames.String,custom=True).Set(value)
        scene=UsdPhysics.Scene.Define(s,'/physics_scene');scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1));scene.CreateGravityMagnitudeAttr(9.81)
        phys=PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim());phys.CreateEnableGPUDynamicsAttr(False);phys.CreateBroadphaseTypeAttr('MBP');phys.CreateTimeStepsPerSecondAttr(240);phys.CreateSolverTypeAttr('TGS');phys.CreateEnableCCDAttr(True);phys.CreateEnableStabilizationAttr(True)
        dome=UsdLux.DomeLight.Define(s,'/Lighting/Dome');dome.CreateIntensityAttr(800.)
        sun=UsdLux.DistantLight.Define(s,'/Lighting/Key');sun.CreateIntensityAttr(800.);UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(25,-35,-35))
        for prim in s.Traverse():
            for attr in prim.GetAttributes():
                for t in attr.GetConnections():assert s.GetAttributeAtPath(t),(attr.GetPath(),t)
            for rel in prim.GetRelationships():
                for t in rel.GetTargets():assert s.GetPrimAtPath(t.GetPrimPath()),(rel.GetPath(),t)
        cams=[p for p in s.Traverse() if p.IsA(UsdGeom.Camera)]
        assert len(cams)==1 and len(dof_joints)==18
        mimics=[p for p in s.Traverse() if any('PhysxMimicJointAPI' in a for a in p.GetAppliedSchemas())]
        assert len(mimics)==11,len(mimics)
        s.GetRootLayer().Save()
        layers,assets,missing=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(path.resolve())))
        assert len(layers)==1 and not assets and not missing
        report['models'][side]={'file':path.name,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                               'rigid_bodies':len(bodies),'joints':len(joints),'dofs':18,'native_mimic':len(mimics),
                               'cameras':len(cams),'pruned_external_filters':pruned,'home':{n:home[n] for n in names},
                               'base_pose':transform.tolist(),'articulation_root':str(fixed.GetPath()),'model_root':rp}
    assert hashlib.sha256(a.source.read_bytes()).hexdigest()==original_hash
    report['status']='passed';(work/'build_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print('SINGLE_ARMS_BUILD_PASSED',flush=True)


if __name__=='__main__':main()
