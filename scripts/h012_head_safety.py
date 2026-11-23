"""H012头壳防碰：保守角度限位及仅涉及头部的原生自碰撞。"""
import itertools

HEAD_LIMITS_DEG = {'head_yaw_joint':(-15.,15.),'head_pitch_joint':(-1.,60.)}


def apply(stage, support_components):
    from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,Sdf,Gf
    import numpy as np
    from scipy.spatial import ConvexHull
    root=stage.GetDefaultPrim()
    bodies=[p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    lookup={p.GetName():p for p in bodies}
    assert 'head_link' in lookup and 'head_yaw_link' in lookup
    art=next(p for p in bodies if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    PhysxSchema.PhysxArticulationAPI.Apply(art).CreateEnabledSelfCollisionsAttr(True)
    # 6.2导入器的共享Newton字段也被PhysX消费，必须同时覆盖。
    art.CreateAttribute('newton:selfCollisionEnabled',Sdf.ValueTypeNames.Bool,custom=False).Set(True)
    heads={'head_link','head_yaw_link'}
    for name in heads:PhysxSchema.PhysxContactReportAPI.Apply(lookup[name]).CreateThresholdAttr(0.)
    filtered=0
    for a,b in itertools.combinations(bodies,2):
        names={a.GetName(),b.GetName()}
        # 其它机构沿用原来的自碰撞关闭状态，尤其不能让四连杆自己互顶。
        if not names.intersection(heads) or names==heads or names=={'head_yaw_link','torso_link'}:
            UsdPhysics.FilteredPairsAPI.Apply(a).CreateFilteredPairsRel().AddTarget(b.GetPath());filtered+=1
    colliders=[p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.CollisionAPI)]
    def owner(p):
        while p and not p.HasAPI(UsdPhysics.RigidBodyAPI):p=p.GetParent()
        return p
    head_shapes=[p for p in colliders if owner(p).GetName() in heads]
    base_shapes=[p for p in colliders if owner(p).GetName()=='base_link']
    assert len(head_shapes)==2 and len(base_shapes)==1
    for h in head_shapes:
        for b in base_shapes:
            # 底盘+立柱的大单凸包会填满空腔，不能拿它当头部防碰面。
            UsdPhysics.FilteredPairsAPI.Apply(h).CreateFilteredPairsRel().AddTarget(b.GetPath())
    for p in colliders:
        if owner(p).GetName() in heads|{'torso_link','chest_camera_link','lift_top_link'}:
            api=PhysxSchema.PhysxCollisionAPI.Apply(p);api.CreateContactOffsetAttr(.0005);api.CreateRestOffsetAttr(0.)
    base=lookup['base_link'];inverse=UsdGeom.XformCache().GetLocalToWorldTransform(base).GetInverse()
    created=[]
    for component,world_points in support_components:
        points=np.array([inverse.Transform(Gf.Vec3d(*v)) for v in world_points]);hull=ConvexHull(points)
        # 独立连通件逐个取凸包，保留立柱/导轨之间的空隙；纯碰撞形状隐藏。
        ids=hull.vertices;remap={int(v):i for i,v in enumerate(ids)}
        faces=np.array([[remap[int(v)] for v in face] for face in hull.simplices])
        mesh=UsdGeom.Mesh.Define(stage,base.GetPath().AppendPath('HeadSafetyColliders/Support_'+str(component)))
        mesh.CreatePointsAttr([Gf.Vec3f(*v) for v in points[ids]]);mesh.CreateFaceVertexCountsAttr([3]*len(faces));mesh.CreateFaceVertexIndicesAttr(faces.reshape(-1).tolist())
        mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True);mesh.CreateVisibilityAttr('invisible')
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('convexHull')
        api=PhysxSchema.PhysxCollisionAPI.Apply(mesh.GetPrim());api.CreateContactOffsetAttr(.0005);api.CreateRestOffsetAttr(0.)
        created.append(str(mesh.GetPath()))
    joints=[]
    for name,(lo,hi) in HEAD_LIMITS_DEG.items():
        p=next(p for p in Usd.PrimRange(root) if p.GetName()==name and p.IsA(UsdPhysics.RevoluteJoint))
        j=UsdPhysics.RevoluteJoint(p);j.GetLowerLimitAttr().Set(lo);j.GetUpperLimitAttr().Set(hi)
        p.CreateAttribute('routeManager:positionLimitSource',Sdf.ValueTypeNames.String,custom=True).Set('当前CAD头壳/立柱/胸壳组合几何扫描所得保守仿真范围，非厂家真机机械限位')
        joints.append({'name':name,'lower_deg':lo,'upper_deg':hi})
    root.CreateAttribute('routeManager:headCollisionPolicy',Sdf.ValueTypeNames.String,custom=True).Set('原生头部自碰撞开启；头壳/颈部对机身与臂部，后方立柱5个独立凸包；相邻安装界面过滤；其它机构互碰保持关闭')
    return {'limits':joints,'support_colliders':created,'filtered_non_head_pairs':filtered,'support_contact_offset_m':.0005,'hardware_limits_confirmed':False}
