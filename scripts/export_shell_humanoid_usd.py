"""导出已确认的外壳人形和左右独立臂；在SimulationApp后调用build。"""
import hashlib
import json
from pathlib import Path


def build(source, output, drive_reference=None):
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema
    from usd.schema.isaac.robot_schema import ApplyRobotAPI, Attributes, Relations

    source,output=Path(source),Path(output)
    output.mkdir(parents=True,exist_ok=True)
    src=Usd.Stage.Open(str(source))
    assert src and UsdGeom.GetStageMetersPerUnit(src)==1.
    src=Usd.Stage.Open(src.Flatten())
    assert not any(p.IsInstance() for p in src.Traverse())
    removed_mimic=[]
    for prim in src.Traverse():
        assert not any('mimic' in name.lower() for name in prim.GetAppliedSchemas()),'源模型须沿用软件mimic'
        for prop in list(prim.GetProperties()):
            if prop.GetName().startswith('newton:mimic'):
                # 旧导入器剥掉MimicAPI后仍留了旧机器人路径，导出不携带休眠引用。
                removed_mimic.append(str(prop.GetPath()))
                prim.RemoveProperty(prop.GetName())
    oldroot=src.GetDefaultPrim().GetPath()
    source_root=next(p for p in src.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    result={'source':str(source),'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
            'removed_inactive_mimic_metadata':removed_mimic,'models':{}}
    if drive_reference is not None:
        from configure_shell_drives import apply_reference
        result['drive_reference']=apply_reference(src,drive_reference)
        result['control_mode']='仿真参考位置驱动；须作正常重力和运动验收'
    else:
        zero=[]
        for p in src.Traverse():
            if p.GetName().startswith(('tn__ZX','tn__CL')):continue
            if not (p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)):continue
            kind='angular' if p.IsA(UsdPhysics.RevoluteJoint) else 'linear'
            d=UsdPhysics.DriveAPI(p,kind)
            if not d or not (d.GetStiffnessAttr().Get() or 0.)>0:zero.append(p.GetName())
        result['zero_position_gain_joints_excluding_base']=zero
        result['control_mode']=('源位置驱动完整，沿用源仿真参考增益' if not zero else
            '存在零增益关节；须外部力矩控制或另配位置驱动，不能以零重力开合替代运行验收')

    def audit(stage,path,expected_bodies,expected_dofs):
        bodies={p.GetPath() for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
        roots=[p.GetPath() for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        joints=[p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)]
        assert len(roots)==1 and len(bodies)==expected_bodies
        adjacency={x:set() for x in bodies};dofs=[]
        for prim in joints:
            j=UsdPhysics.Joint(prim)
            a=j.GetBody0Rel().GetTargets();b=j.GetBody1Rel().GetTargets()
            for t in a+b:
                assert t in bodies or (prim.GetName()=='root_joint' and t==stage.GetDefaultPrim().GetPath()),(str(prim.GetPath()),str(t))
            if a and b and a[0] in bodies and b[0] in bodies:
                adjacency[a[0]].add(b[0]);adjacency[b[0]].add(a[0])
            if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):dofs.append(prim.GetName())
        visited=set();pending=list(roots)
        while pending:
            p=pending.pop()
            if p in visited:continue
            visited.add(p);pending.extend(adjacency[p]-visited)
        assert visited==bodies
        assert len(dofs)==expected_dofs,(str(path),len(dofs))
        for p in stage.Traverse():
            for r in p.GetRelationships():
                for t in r.GetTargets():assert stage.GetPrimAtPath(t.GetPrimPath()),(str(p.GetPath()),str(t))
            for a in p.GetAttributes():
                for t in a.GetConnections():assert stage.GetPropertyAtPath(t),(str(p.GetPath()),str(t))
                if str(a.GetTypeName())=='asset':
                    value=a.Get()
                    assert value is None or not value.path,('存在外部资产依赖',str(p.GetPath()),a.GetName(),str(value))
        stage.GetRootLayer().Export(str(path),args={'format':'usdc'})
        # USD会缓存同一路径的旧层；用磁盘新读的匿名层验证，避免误验上次产物。
        reopened=Usd.Stage.Open(Sdf.Layer.OpenAsAnonymous(str(path)))
        assert not [x for x in reopened.GetUsedLayers() if x.realPath]
        assert len([p for p in reopened.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)])==expected_bodies
        mimic={}
        for n in dofs:
            if '_gripper_' not in n:continue
            side=n.split('_gripper_')[0]
            multiplier=-1. if n.endswith(('left_main_joint','left_3_joint')) else -.15 if n.endswith('_1_joint') else 1.
            mimic[n]={'leader':side+'_gripper_right_2_joint','multiplier':multiplier,'offset':0.}
        initial={};drive_targets={}
        for prim in joints:
            n=prim.GetName()
            if n not in dofs:continue
            kind='angular' if prim.IsA(UsdPhysics.RevoluteJoint) else 'linear'
            state=prim.GetAttribute('state:'+kind+':physics:position')
            value=state.Get() if state else 0.
            initial[n]=float(np.deg2rad(value or 0.)) if kind=='angular' else float(value or 0.)
            drive=UsdPhysics.DriveAPI(prim,kind)
            target=drive.GetTargetPositionAttr().Get() if drive else 0.
            drive_targets[n]=float(np.deg2rad(target or 0.)) if kind=='angular' else float(target or 0.)
        return {'file':path.name,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
            'default_prim':str(stage.GetDefaultPrim().GetPath()),'articulation_root':str(roots[0]),
            'rigid_bodies':len(bodies),'joints':len(joints),'raw_dof_count':len(dofs),'dof_names':dofs,
            'software_mimic':mimic,'default_joint_positions_rad':initial,
            'default_drive_targets_rad':drive_targets,'external_geometry_dependencies':0}

    human_path=output/'humanoid_shell_ctag2f120.usd'
    result['models']['humanoid']=audit(src,human_path,58,49)
    source_cache=UsdGeom.XformCache()
    for side,base_name in [('right','YB'),('left','ZB')]:
        base=next(p for p in src.Traverse() if p.GetName()==base_name and p.HasAPI(UsdPhysics.RigidBodyAPI))
        oldarm=base.GetPath();newroot=Sdf.Path('/RM65_'+side.capitalize()+'Arm')
        newarm=newroot.AppendPath('Geometry/'+base_name)
        arm=Usd.Stage.CreateInMemory()
        root=UsdGeom.Xform.Define(arm,newroot).GetPrim();arm.SetDefaultPrim(root)
        UsdGeom.SetStageMetersPerUnit(arm,1.);UsdGeom.SetStageUpAxis(arm,'Z')
        arm.SetMetadata('kilogramsPerUnit',1.)
        arm.DefinePrim(newroot.AppendChild('Geometry'),'Scope')
        arm.DefinePrim(newroot.AppendChild('Physics'),'Scope')
        Sdf.CopySpec(src.GetRootLayer(),oldarm,arm.GetRootLayer(),newarm)
        for material_name in ['Materials','VisualMaterials']:
            path=oldroot.AppendChild(material_name)
            if src.GetPrimAtPath(path):Sdf.CopySpec(src.GetRootLayer(),path,arm.GetRootLayer(),newroot.AppendChild(material_name))
        kept={p.GetPath() for p in Usd.PrimRange(base) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
        selected=[]
        for p in src.Traverse():
            if not p.IsA(UsdPhysics.Joint):continue
            j=UsdPhysics.Joint(p);a=j.GetBody0Rel().GetTargets();b=j.GetBody1Rel().GetTargets()
            if a and b and a[0] in kept and b[0] in kept:
                Sdf.CopySpec(src.GetRootLayer(),p.GetPath(),arm.GetRootLayer(),newroot.AppendPath('Physics/'+p.GetName()))
                selected.append(p)
        assert len(selected)==21
        def mapped(path):
            if path.HasPrefix(oldarm):return path.ReplacePrefix(oldarm,newarm)
            if path.HasPrefix(oldroot):return path.ReplacePrefix(oldroot,newroot)
            return path
        for p in list(arm.Traverse()):
            # 只重建语义连接关系，原物理、惯量、驱动和网格均保留。
            for prop in list(p.GetProperties()):
                if prop.GetName().startswith('isaac:physics:'):p.RemoveProperty(prop.GetName())
            for rel in p.GetRelationships():rel.SetTargets([mapped(x) for x in rel.GetTargets()])
            for attr in p.GetAttributes():
                if attr.GetConnections():attr.SetConnections([mapped(x) for x in attr.GetConnections()])
        # 从原第一轴的实际轴向求整体旋转，将独立臂摆成基座朝上；不改内部关节帧。
        first=next(p for p in selected if p.IsA(UsdPhysics.RevoluteJoint)
                   and UsdPhysics.Joint(p).GetBody0Rel().GetTargets()==[oldarm])
        j=UsdPhysics.RevoluteJoint(first)
        axis=Gf.Vec3d(*{'X':(1,0,0),'Y':(0,1,0),'Z':(0,0,1)}[j.GetAxisAttr().Get()])
        q=j.GetLocalRot0Attr().Get()
        frame=Gf.Matrix4d().SetRotate(Gf.Quatd(q.GetReal(),Gf.Vec3d(q.GetImaginary())))
        direction=frame.TransformDir(axis).GetNormalized()
        rotation=Gf.Rotation(direction,Gf.Vec3d(0,0,1))
        matrix=Gf.Matrix4d().SetRotate(rotation)
        minima=[]
        for p in Usd.PrimRange(base):
            if not p.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(p).ComputePurpose() not in ('default','render'):continue
            owner=p.GetParent()
            while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):owner=owner.GetParent()
            if owner!=base:continue
            local=source_cache.GetLocalToWorldTransform(p)*source_cache.GetLocalToWorldTransform(base).GetInverse()
            a=np.asarray(local);vertices=np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
            vertices=vertices@a[:3,:3]+a[3,:3]
            minima.append(float((vertices@np.asarray(matrix)[:3,:3])[:,2].min()))
        height=-min(minima)
        matrix.SetRow(3,Gf.Vec4d(0,0,height,1))
        assert (matrix.TransformDir(direction)-Gf.Vec3d(0,0,1)).GetLength()<1e-10
        xf=UsdGeom.Xformable(arm.GetPrimAtPath(newarm));xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(matrix)
        root_body=arm.GetPrimAtPath(newarm)
        UsdPhysics.ArticulationRootAPI.Apply(root_body)
        # 原模型未应用PhysxArticulationAPI；额外应用会把默认自碰撞改成true，
        # 四连杆凸包会互顶。仅复制原先确有的根API，不引入新的默认物理设置。
        if source_root.HasAPI(PhysxSchema.PhysxArticulationAPI):
            PhysxSchema.PhysxArticulationAPI.Apply(root_body)
        if 'NewtonArticulationRootAPI' in source_root.GetAppliedSchemas():
            root_body.AddAppliedSchema('NewtonArticulationRootAPI')
            definition=Usd.SchemaRegistry().FindAppliedAPIPrimDefinition('NewtonArticulationRootAPI')
            for name in definition.GetPropertyNames():
                attr=source_root.GetAttribute(name)
                if attr and attr.Get() is not None:
                    root_body.CreateAttribute(name,attr.GetTypeName(),custom=attr.IsCustom()).Set(attr.Get())
        for attr in source_root.GetAttributes():
            if attr.GetName().startswith('physxArticulation:'):
                root_body.CreateAttribute(attr.GetName(),attr.GetTypeName(),custom=attr.IsCustom()).Set(attr.Get())
        anchor=UsdPhysics.FixedJoint.Define(arm,newroot.AppendPath('Physics/WorldFixedJoint'))
        anchor.CreateBody1Rel().SetTargets([newarm])
        anchor.CreateLocalPos0Attr(Gf.Vec3f(matrix.ExtractTranslation()))
        q=matrix.ExtractRotationQuat()
        anchor.CreateLocalRot0Attr(Gf.Quatf(q.GetReal(),Gf.Vec3f(q.GetImaginary())))
        anchor.CreateLocalPos1Attr(Gf.Vec3f(0));anchor.CreateLocalRot1Attr(Gf.Quatf(1))
        ApplyRobotAPI(root)
        root.GetAttribute(Attributes.ROBOT_TYPE.name).Set('Manipulator')
        assert len(root.GetRelationship(Relations.ROBOT_LINKS.name).GetTargets())==22
        cache=UsdGeom.XformCache();max_error=0.;preserved=0
        old_base_world=source_cache.GetLocalToWorldTransform(base)
        for oldpath in kept:
            old=src.GetPrimAtPath(oldpath);new=arm.GetPrimAtPath(mapped(oldpath))
            expected=source_cache.GetLocalToWorldTransform(old)*old_base_world.GetInverse()*matrix
            error=np.max(np.abs(np.asarray(expected)-np.asarray(cache.GetLocalToWorldTransform(new))))
            max_error=max(max_error,float(error))
            for attr in old.GetAttributes():
                if attr.GetName().startswith(('physics:','physxRigidBody:','drive:')):
                    assert attr.Get()==new.GetAttribute(attr.GetName()).Get(),(str(oldpath),attr.GetName())
                    preserved+=1
        assert max_error<1e-10
        path=output/(side+'_arm_shell_ctag2f120.usd')
        result['models'][side+'_arm']=audit(arm,path,22,18)
        result['models'][side+'_arm'].update({'source_arm_root':str(oldarm),
            'standalone_base_transform_row_vectors':np.asarray(matrix).tolist(),
            'pose_equivalence_max_error':max_error,'physical_body_attributes_preserved':preserved,
            'base_mode':'固定基座，第一关节轴对齐世界+Z，底面z=0；原内部关节与安装关系不变'})
    (output/'manifest.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    return result
