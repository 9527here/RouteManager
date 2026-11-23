"""经现有主线程导出场景副本、实测位姿及碰撞几何，不移动机器人。"""
def _shape_in_body(body_world,shape_world):
    """Native刚体帧不带缩放，保留USD祖先的固有尺寸换算。"""
    import numpy as np
    scale=np.linalg.norm(body_world[:3,:3],axis=0)
    if not np.isfinite(scale).all() or np.any(scale<=0):raise ValueError('碰撞刚体缩放无效')
    matrix=np.linalg.inv(body_world)@shape_world
    matrix[:3,:]=np.diag(scale)@matrix[:3,:]
    return matrix

def snapshot(executor, output):
    import json
    from pathlib import Path
    import numpy as np
    from scipy.spatial.transform import Rotation
    from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema
    import omni.usd
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    stage=omni.usd.get_context().get_stage()
    stage.GetRootLayer().Export(str(output/'scene_root.usda'))
    stage.Flatten().Export(str(output/'scene_flat.usdc'))
    robot=executor.articulation
    def T(pos,quat):
        m=np.eye(4);m[:3,:3]=Rotation.from_quat(quat).as_matrix();m[:3,3]=pos;return m
    def anchor(pos,quat):
        return T(list(pos),[*quat.GetImaginary(),quat.GetReal()]).tolist()
    pose={}
    for view in [robot]+[v for n in ['_oxford_devices'] if hasattr(executor,n) for v in getattr(executor,n).devices.values()]+list(executor._l3_station.runtime.devices.values()):
        vals=np.asarray(view._physics_view.get_link_transforms())[0]
        paths=view._physics_view.link_paths[0]
        for path,v in zip(paths,vals):pose[path]=T(v[:3],v[3:]).tolist()
    r={'robot_root':executor.robot_prim_path,'names':list(robot.dof_names),
       'q':np.asarray(robot.get_joint_positions()).reshape(-1).tolist(),
       'targets':np.asarray(robot._physics_view.get_dof_position_targets()).reshape(-1).tolist(),
       'gains':[np.asarray(v).tolist() for v in robot.get_gains()],
       'max_forces':np.asarray(robot._physics_view.get_dof_max_forces()).tolist(),
       'limits':np.asarray(robot.get_dof_limits()).tolist(),
       'poses':pose,'joints':[],'bodies':{},'shapes':[],
       'mimic':getattr(executor,'_mimic_map',None),
       'physics_dt':executor.world.get_physics_dt()}
    arrays={};cache=UsdGeom.XformCache()
    for p in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()):
        if not p.IsActive():continue
        path=str(p.GetPath())
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            r['bodies'][path]={'name':p.GetName(),'robot':path.startswith(executor.robot_prim_path+'/')}
        if p.IsA(UsdPhysics.Joint) and path.startswith(executor.robot_prim_path+'/'):
            j=UsdPhysics.Joint(p);b0=j.GetBody0Rel().GetTargets();b1=j.GetBody1Rel().GetTargets()
            # 移动场景保留但禁用了台架约束；它不是活动关节树的一条边。
            if j.GetJointEnabledAttr().Get() is False:
                r.setdefault('disabled_joints',[]).append(path)
                continue
            # 世界固定约束是根的外部锚定，不能把base_link误判成有机器人父节点。
            if not b0:
                r.setdefault('world_anchors',[]).append({'path':path,'body1':[str(x) for x in b1]})
                continue
            r['joints'].append({'name':p.GetName(),'path':path,'type':p.GetTypeName(),
                'body0':str(b0[0]) if b0 else None,'body1':str(b1[0]) if b1 else None,
                'T0':anchor(j.GetLocalPos0Attr().Get(),j.GetLocalRot0Attr().Get()),
                'T1':anchor(j.GetLocalPos1Attr().Get(),j.GetLocalRot1Attr().Get()),
                'axis':p.GetAttribute('physics:axis').Get(),
                'collision_enabled':j.GetCollisionEnabledAttr().Get()})
        if not p.HasAPI(UsdPhysics.CollisionAPI) or UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is False:continue
        if p.HasAPI(PhysxSchema.PhysxTriggerAPI):
            r.setdefault('trigger_shapes',[]).append(path)
            continue
        owner=p
        while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):owner=owner.GetParent()
        body=str(owner.GetPath()) if owner else None
        matrix=np.array(cache.GetLocalToWorldTransform(p)).T
        if body:
            body_world=np.array(cache.GetLocalToWorldTransform(owner)).T
            # Native刚体位姿不含USD祖先缩放；人物厘米资产须把固有缩放保留在形状上。
            matrix=_shape_in_body(body_world,matrix)
            pose.setdefault(body,np.array(cache.GetLocalToWorldTransform(owner)).T.tolist())
        row={'path':path,'body':body,'type':p.GetTypeName(),'robot':bool(body and body.startswith(executor.robot_prim_path+'/')),
             'approximation':UsdPhysics.MeshCollisionAPI(p).GetApproximationAttr().Get() if p.HasAPI(UsdPhysics.MeshCollisionAPI) else None}
        if p.IsA(UsdGeom.Mesh):
            m=UsdGeom.Mesh(p);vertices=np.asarray(m.GetPointsAttr().Get(),dtype=np.float64)
            counts=list(m.GetFaceVertexCountsAttr().Get());idx=list(m.GetFaceVertexIndicesAttr().Get());faces=[];start=0
            for n in counts:
                for k in range(1,n-1):faces.append([idx[start],idx[start+k],idx[start+k+1]])
                start+=n
        elif p.IsA(UsdGeom.Cube):
            import itertools
            vertices=np.array(list(itertools.product([-1,1],repeat=3)))*float(UsdGeom.Cube(p).GetSizeAttr().Get())/2
            from scipy.spatial import ConvexHull
            faces=ConvexHull(vertices).simplices
        elif p.IsA(UsdGeom.Capsule) or p.IsA(UsdGeom.Sphere):
            # 新布局的人物胶囊也必须进入环境模型；外包盒保守覆盖圆端，不忽略碰撞。
            import itertools
            radius=float(p.GetAttribute('radius').Get())
            half=np.full(3,radius)
            if p.IsA(UsdGeom.Capsule):
                half['XYZ'.index(p.GetAttribute('axis').Get())]+=float(p.GetAttribute('height').Get())/2
            vertices=np.array(list(itertools.product(*[(-v,v) for v in half])))
            from scipy.spatial import ConvexHull
            faces=ConvexHull(vertices).simplices
            row['approximation']='conservative_box'
            row['source_shape_type']=p.GetTypeName()
        else:
            row['matrix']=matrix.tolist()
            row['attributes']={a.GetName():str(a.Get()) for a in p.GetAttributes() if a.GetName() in ['axis','radius','height','extent']}
            r['shapes'].append(row);continue
        key=f'shape_{len(r["shapes"])}'
        vertices=vertices@matrix[:3,:3].T+matrix[:3,3]
        arrays[key+'_v']=vertices;arrays[key+'_f']=np.asarray(faces,dtype=np.int32)
        row['key']=key;r['shapes'].append(row)
    np.savez_compressed(output/'geometry.npz',**arrays)
    (output/'snapshot.json').write_text(json.dumps(r,ensure_ascii=False,indent=2))
    return {'robot_shapes':sum(x['robot'] for x in r['shapes']),'all_shapes':len(r['shapes']),'robot_joints':len(r['joints'])}
