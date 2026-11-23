"""导出新命名、默认姿态、原生PhysX夹爪与相机；不携带运行时渲染产品。"""
import hashlib
import json
import shutil
from pathlib import Path


def build(source_stage, output, source_root='/World/H012Preview', variants=None, filenames=None):
    import numpy as np
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Sdf, Gf, PhysxSchema
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    src=Usd.Stage.Open(source_stage.Flatten());oldroot=Sdf.Path(source_root)
    root_prim=src.GetPrimAtPath(oldroot);assert root_prim
    cache=UsdGeom.XformCache()
    bodies={str(p.GetPath()):p for p in Usd.PrimRange(root_prim) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    joints=[p for p in Usd.PrimRange(root_prim) if p.IsA(UsdPhysics.Joint)]
    source_art=next(p for p in bodies.values() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    home=dict(zip(root_prim.GetAttribute('routeManager:homeJointNames').Get(),root_prim.GetAttribute('routeManager:homeJointPositions').Get()))
    material_scopes=[p for p in root_prim.GetChildren() if p.GetName() not in ('Geometry','Physics')
                     and any(q.IsA(UsdShade.Material) for q in Usd.PrimRange(p))]
    results={}
    variants=set(variants or ('humanoid','dual_arms','left_arm','right_arm'))
    filenames=filenames or {}

    def remap_props(stage, mapped):
        for prim in stage.Traverse():
            for rel in prim.GetRelationships():rel.SetTargets([mapped(t) for t in rel.GetTargets()])
            for attr in prim.GetAttributes():
                if attr.GetConnections():attr.SetConnections([mapped(t) for t in attr.GetConnections()])

    def pack_materials(stage):
        bindings=[];used=set()
        for prim in stage.Traverse():
            if prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Subset):
                material,_=UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
                if material:
                    bindings.append((str(prim.GetPath()),str(material.GetPath())));used.add(str(material.GetPath()))
        # 将有效绑定固化到网格/面子集，清掉被强绑定覆盖的旧红色/贴图依赖。
        for prim in stage.Traverse():
            for rel in list(prim.GetRelationships()):
                if rel.GetName().startswith('material:binding'):prim.RemoveProperty(rel.GetName())
        for prim_path,material_path in bindings:
            UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(prim_path)).Bind(UsdShade.Material(stage.GetPrimAtPath(material_path)))
        for prim in list(stage.Traverse()):
            if not prim:continue
            if prim.IsA(UsdShade.Material) and str(prim.GetPath()) not in used:stage.RemovePrim(prim.GetPath())
        # 只保留从材质输出实际可达的Shader，去掉已断开的历史涂装贴图节点。
        for path in used:
            material=stage.GetPrimAtPath(path);reachable=set();pending=[]
            for attr in material.GetAttributes():pending.extend(t.GetPrimPath() for t in attr.GetConnections())
            while pending:
                p=pending.pop()
                if str(p) in reachable:continue
                reachable.add(str(p));node=stage.GetPrimAtPath(p)
                for attr in node.GetAttributes():pending.extend(t.GetPrimPath() for t in attr.GetConnections())
            for node in list(Usd.PrimRange(material)):
                if node.IsA(UsdShade.Shader) and str(node.GetPath()) not in reachable:stage.RemovePrim(node.GetPath())
        textures={}
        for prim in stage.Traverse():
            for attr in prim.GetAttributes():
                if str(attr.GetTypeName())!='asset':continue
                asset=attr.Get()
                if asset is None or not asset.path:continue
                origin=Path(asset.resolvedPath or asset.path)
                if not origin.is_file():raise RuntimeError('实际材质依赖无法解析：'+str(origin))
                digest=hashlib.sha256(origin.read_bytes()).hexdigest();relative='textures/'+origin.stem+'_'+digest[:12]+origin.suffix
                destination=output/relative;destination.parent.mkdir(exist_ok=True)
                if not destination.exists():shutil.copy2(origin,destination)
                attr.Set(Sdf.AssetPath(relative));textures[relative]=digest
        return {'effective_materials':len(used),'texture_dependencies':textures}

    def audit(stage,label,path):
        rigid=[p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        roots=[p for p in rigid if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        js=[p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)]
        movable=[p for p in js if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)]
        cameras=[p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)]
        for camera in cameras:UsdGeom.Imageable(camera).MakeInvisible()
        stage.GetDefaultPrim().CreateAttribute('routeManager:cameraHelpersHidden',Sdf.ValueTypeNames.Bool,custom=True).Set(True)
        assert len(roots)==1,label
        all_names=[p.GetName() for p in rigid+js];assert len(all_names)==len(set(all_names))
        adjacency={str(p.GetPath()):set() for p in rigid};native=0
        for prim in js:
            j=UsdPhysics.Joint(prim);a=j.GetBody0Rel().GetTargets();b=j.GetBody1Rel().GetTargets()
            if a and b and str(a[0]) in adjacency and str(b[0]) in adjacency:
                adjacency[str(a[0])].add(str(b[0]));adjacency[str(b[0])].add(str(a[0]))
            if any(s.startswith('PhysxMimicJointAPI:') for s in prim.GetAppliedSchemas()):
                native+=1;assert not prim.HasAPI(UsdPhysics.DriveAPI,'angular')
        reached=set();pending=[str(roots[0].GetPath())]
        while pending:
            p=pending.pop()
            if p in reached:continue
            reached.add(p);pending.extend(adjacency[p]-reached)
        assert reached==set(adjacency),label
        for prim in stage.Traverse():
            assert prim.GetTypeName() not in ('RenderProduct','OmniGraph'),str(prim.GetPath())
            for rel in prim.GetRelationships():
                invalid=[t for t in rel.GetTargets() if not stage.GetPrimAtPath(t.GetPrimPath())]
                if invalid and (rel.GetName().startswith('isaac:') or rel.GetName()=='routeManager:calibrationSourceCamera'):
                    rel.SetTargets([t for t in rel.GetTargets() if t not in invalid])
                else:assert not invalid,(str(prim.GetPath()),rel.GetName(),invalid)
            for attr in prim.GetAttributes():
                assert all(stage.GetPropertyAtPath(t) for t in attr.GetConnections()),str(attr.GetPath())
        material_info=pack_materials(stage)
        # 重新生成语义树；物理连接和原生Mimic关系始终保留。
        from usd.schema.isaac.robot_schema import ApplyRobotAPI
        ApplyRobotAPI(stage.GetDefaultPrim())
        stage.GetRootLayer().Export(str(path),args={'format':'usdc'})
        reopen=Usd.Stage.Open(Sdf.Layer.OpenAsAnonymous(str(path)))
        assert len([p for p in reopen.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)])==len(rigid)
        assert not any(p.GetTypeName() in ('RenderProduct','OmniGraph') for p in reopen.Traverse())
        return {'file':path.name,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'default_prim':str(stage.GetDefaultPrim().GetPath()),'articulation_root':str(roots[0].GetPath()),'rigid_bodies':len(rigid),'physical_joints':len(js),'raw_dofs':len(movable),'native_mimic_constraints':native,'camera_prims':len(cameras),'camera_roles':sorted(set(p.GetAttribute('routeManager:role').Get() for p in cameras)),'default_joint_positions':{p.GetName():home[p.GetName()] for p in movable},'render_products':0,'requires_external_json':False,**material_info}

    for label,newname,base_names in [('humanoid','H012Humanoid',None),('dual_arms','H012DualArms',['torso_link']),('left_arm','H012LeftArm',['left_arm_base_link']),('right_arm','H012RightArm',['right_arm_base_link'])]:
        if label not in variants:continue
        stage=Usd.Stage.CreateInMemory();newroot=Sdf.Path('/'+newname)
        if base_names is None:
            Sdf.CopySpec(src.GetRootLayer(),oldroot,stage.GetRootLayer(),newroot)
            mapped=lambda p:p.ReplacePrefix(oldroot,newroot) if p.HasPrefix(oldroot) else p
        else:
            stage.DefinePrim(newroot,'Xform');stage.DefinePrim(newroot.AppendChild('Geometry'),'Scope');stage.DefinePrim(newroot.AppendChild('Physics'),'Scope')
            base=next(p for p in bodies.values() if p.GetName()==base_names[0]);oldbase=base.GetPath();newbase=newroot.AppendPath('Geometry/'+base.GetName())
            Sdf.CopySpec(src.GetRootLayer(),oldbase,stage.GetRootLayer(),newbase)
            if label=='dual_arms':
                for prim in list(Usd.PrimRange(stage.GetPrimAtPath(newbase))):
                    if not prim:continue
                    if prim.HasAPI(UsdPhysics.RigidBodyAPI) and prim.GetName() not in ('torso_link',) and not prim.GetName().startswith(('left_arm_','right_arm_','left_gripper','right_gripper')):stage.RemovePrim(prim.GetPath())
            matrix=cache.GetLocalToWorldTransform(base);xf=UsdGeom.Xformable(stage.GetPrimAtPath(newbase));xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(matrix)
            for scope in material_scopes:Sdf.CopySpec(src.GetRootLayer(),scope.GetPath(),stage.GetRootLayer(),newroot.AppendChild(scope.GetName()))
            kept={str(p.GetPath()).replace(str(newbase),str(oldbase),1) for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
            for prim in joints:
                j=UsdPhysics.Joint(prim);a=j.GetBody0Rel().GetTargets();b=j.GetBody1Rel().GetTargets()
                if a and b and str(a[0]) in kept and str(b[0]) in kept:Sdf.CopySpec(src.GetRootLayer(),prim.GetPath(),stage.GetRootLayer(),newroot.AppendPath('Physics/'+prim.GetName()))
            def mapped(p):
                if p.HasPrefix(oldbase):return p.ReplacePrefix(oldbase,newbase)
                if p.HasPrefix(oldroot):return p.ReplacePrefix(oldroot,newroot)
                return p
            body=stage.GetPrimAtPath(newbase);UsdPhysics.ArticulationRootAPI.Apply(body)
            if source_art.HasAPI(PhysxSchema.PhysxArticulationAPI):PhysxSchema.PhysxArticulationAPI.Apply(body)
            # 6.2导入器把通用根开关放在Newton schema；PhysX也消费其中的
            # selfCollisionEnabled。提取单臂时必须保留源false，避免四连杆互顶。
            if 'NewtonArticulationRootAPI' in source_art.GetAppliedSchemas():
                body.AddAppliedSchema('NewtonArticulationRootAPI')
                definition=Usd.SchemaRegistry().FindAppliedAPIPrimDefinition('NewtonArticulationRootAPI')
                for name in definition.GetPropertyNames():
                    attr=source_art.GetAttribute(name)
                    if attr and attr.Get() is not None:body.CreateAttribute(name,attr.GetTypeName(),custom=attr.IsCustom()).Set(attr.Get())
            for attr in source_art.GetAttributes():
                if attr.GetName().startswith('physxArticulation:'):body.CreateAttribute(attr.GetName(),attr.GetTypeName(),custom=attr.IsCustom()).Set(attr.Get())
            anchor=UsdPhysics.FixedJoint.Define(stage,newroot.AppendPath('Physics/world_to_'+label+'_joint'))
            anchor.CreateBody1Rel().SetTargets([newbase]);anchor.CreateLocalPos0Attr(Gf.Vec3f(matrix.ExtractTranslation()));q=matrix.ExtractRotationQuat();anchor.CreateLocalRot0Attr(Gf.Quatf(q.GetReal(),Gf.Vec3f(q.GetImaginary())));anchor.CreateLocalPos1Attr(Gf.Vec3f(0));anchor.CreateLocalRot1Attr(Gf.Quatf(1))
        remap_props(stage,mapped);root=stage.GetPrimAtPath(newroot);stage.SetDefaultPrim(root)
        UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z');stage.SetMetadata('kilogramsPerUnit',1.)
        current_joints=[p for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)]
        cameras=[p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)]
        root.CreateAttribute('routeManager:embeddedSettingsVersion',Sdf.ValueTypeNames.Int,custom=True).Set(1)
        root.CreateAttribute('routeManager:gripperControlMode',Sdf.ValueTypeNames.Token,custom=True).Set('physx_native_mimic')
        root.CreateAttribute('routeManager:cameraRenderPolicy',Sdf.ValueTypeNames.Token,custom=True).Set('on_demand')
        root.CreateAttribute('routeManager:homeJointNames',Sdf.ValueTypeNames.TokenArray,custom=True).Set([p.GetName() for p in current_joints])
        root.CreateAttribute('routeManager:homeJointPositions',Sdf.ValueTypeNames.DoubleArray,custom=True).Set([home[p.GetName()] for p in current_joints])
        root.CreateRelationship('routeManager:cameras',custom=True).SetTargets([p.GetPath() for p in cameras])
        root.CreateRelationship('routeManager:gripperLeaders',custom=True).SetTargets([p.GetPath() for p in current_joints if p.GetName() in ('left_gripper_joint','right_gripper_joint')])
        filename=filenames.get(label,{'humanoid':'humanoid_folded.usd','dual_arms':'dual_arms_folded.usd','left_arm':'left_arm_folded.usd','right_arm':'right_arm_folded.usd'}[label])
        results[label]=audit(stage,label,output/filename)
    manifest={'models':results,'pose':'参考用户侧面图：双臂下垂、腕部前伸、相机在腕上方、双爪张开；保持源侧装方向与整机基坐标系','scope':'Isaac Sim6.2/PhysX原生Mimic；默认姿态/相机已内嵌，不需JSON；无常驻渲染产品'}
    (output/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    return manifest
