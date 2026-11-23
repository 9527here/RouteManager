"""由原旋钮三角面拆成圆盘与下把手碰撞体，保留全部表面，去掉整件凸包的虚填充。"""
import numpy as np

def clip_plane(vertices, faces, normal, boundary, upper):
    normal=np.asarray(normal,dtype=float)
    triangles=[]
    for face in np.asarray(faces,dtype=int):
        polygon=[np.asarray(vertices[index],dtype=float)for index in face]
        output=[]
        for a,b in zip(polygon,polygon[1:]+polygon[:1]):
            da=(float(a@normal)-boundary)*(1 if upper else -1);db=(float(b@normal)-boundary)*(1 if upper else -1)
            if da>=-1e-12:output.append(a)
            if (da>0 and db<0)or(da<0 and db>0):output.append(a+(b-a)*da/(da-db))
        for i in range(1,len(output)-1):
            triangle=np.array([output[0],output[i],output[i+1]])
            if np.linalg.norm(np.cross(triangle[1]-triangle[0],triangle[2]-triangle[0]))>1e-15:triangles.append(triangle)
    if not triangles:raise ValueError('分割平面未形成有效碰撞面')
    points=np.asarray(triangles).reshape(-1,3)
    return points,np.arange(len(points),dtype=np.int32).reshape(-1,3)

def clip_triangles(vertices,faces,axis,boundary,upper):
    return clip_plane(vertices,faces,np.eye(3)[axis],boundary,upper)

def handle_frame(points):
    points=np.asarray(points,dtype=float);radial=points.copy();radial[:,0]=0.
    distance=np.linalg.norm(radial,axis=1)
    tip=radial[distance>=.9*distance.max()].mean(0);down=tip/np.linalg.norm(tip)
    if down[2]>=-.2:raise ValueError('未确认这是向下伸出的旋钮把手')
    axis=np.array([1.,0.,0.]);jaw=np.cross(axis,down);jaw/=np.linalg.norm(jaw)
    radius=.5*float(np.ptp(points@jaw))
    return down,jaw,radius


def install_selector_collision(stage, root, *, body_path=None, mesh_path=None):
    from pxr import UsdGeom,UsdPhysics,UsdShade,Sdf,Gf
    from valve_feedback import _mesh_vertices_in_body
    from pxr import Usd
    body=stage.GetPrimAtPath(body_path or root+'/Handle')
    source=stage.GetPrimAtPath(mesh_path or root+'/Handle/VisualContact')
    if body and not source:
        source=next((p for p in Usd.PrimRange(body)if p.IsA(UsdGeom.Mesh)),None)
    if not body or not source:raise ValueError('缺少旋钮活动把手网格：'+root)
    body_root=str(body.GetPath())
    if stage.GetPrimAtPath(body_root+'/GripCollisionHandle'):return {'already_installed':True}
    mesh=UsdGeom.Mesh(source);points=_mesh_vertices_in_body(source,body)
    counts=list(mesh.GetFaceVertexCountsAttr().Get());indices=list(mesh.GetFaceVertexIndicesAttr().Get());faces=[];offset=0
    for count in counts:
        polygon=indices[offset:offset+count];offset+=count
        for i in range(1,count-1):faces.append([polygon[0],polygon[i],polygon[i+1]])
    down,jaw,radius=handle_frame(points);split=radius*.98
    if np.max(points@down)<=split+.003:raise ValueError('该旋钮没有足够伸出的下把手，不能套用分件夹持')
    material,_=UsdShade.MaterialBindingAPI(source).ComputeBoundMaterial(materialPurpose='physics')
    result={}
    for name,upper in [('GripCollisionHandle',False),('GripCollisionDial',True)]:
        vertices,triangles=clip_plane(points,np.array(faces),down,split,not upper)
        collider=UsdGeom.Mesh.Define(stage,body_root+'/'+name)
        collider.CreatePointsAttr(vertices.astype(np.float32));collider.CreateFaceVertexCountsAttr([3]*len(triangles))
        collider.CreateFaceVertexIndicesAttr(triangles.reshape(-1));collider.CreateSubdivisionSchemeAttr('none')
        collider.CreateVisibilityAttr('invisible');UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(collider.GetPrim()).CreateApproximationAttr('convexHull')
        collider.GetPrim().AddAppliedSchema('PhysxCollisionAPI')
        collider.GetPrim().CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float).Set(.0003)
        collider.GetPrim().CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float).Set(0.)
        if material:UsdShade.MaterialBindingAPI.Apply(collider.GetPrim()).Bind(material,materialPurpose='physics')
        result[name]={'triangles':len(triangles),'min':vertices.min(0).tolist(),'max':vertices.max(0).tolist()}
    UsdPhysics.CollisionAPI(source).CreateCollisionEnabledAttr(False)
    body.SetCustomDataByKey('robot_grasp_collision_revision','radial_handle_split_v2')
    return {'split_projection':split,'handle_down_local':down.tolist(),'parts':result,'source_visual_unchanged':True,'mass_and_drives_unchanged':True}

def lower_handle_profile(vertices):
    from scipy.spatial import ConvexHull
    points=np.asarray(vertices,dtype=float)
    down,jaw,_=handle_frame(points)
    lo=float(np.min(points@down));hi=float(np.max(points@down))
    # 只量实际指垫覆盖的区域：离开圆盘至少1mm，轴向前4mm。
    verts,faces=points,ConvexHull(points).simplices
    verts,faces=clip_plane(verts,faces,down,lo+.001,True)
    front=float(np.max(verts[:,0]));verts,faces=clip_plane(verts,faces,[1,0,0],front-.004,True)
    width=float(np.ptp(verts@jaw))*1000.
    tangent=.5*(float(np.max(verts@jaw))+float(np.min(verts@jaw)))
    position=down*max(hi+.003,lo+.0125)+jaw*tangent
    position[0]=front-.002
    return {'point':position,'jaw':jaw,'down':down,'width_mm':width,'vertices':verts}

def lower_handle_support(vertices):
    return lower_handle_profile(vertices)['vertices']


def axial_handle_split(vertices):
    """识别把手前端与圆盘的轴向间隙；无明确分界时拒绝猜测。"""
    points=np.asarray(vertices,dtype=float)
    if points.ndim!=2 or points.shape[1]!=3 or len(points)<16 or not np.isfinite(points).all():
        raise ValueError('旋钮网格顶点无效')
    x=np.sort(points[:,0]);gaps=np.diff(x)
    candidates=[i for i in range(7,len(x)-8) if gaps[i]>.002]
    if not candidates:raise ValueError('无法从实际几何识别把手和底座的轴向分界')
    i=max(candidates,key=lambda j:gaps[j])
    return {'split_m':float((x[i]+x[i+1])*.5),'gap_m':float(gaps[i]),
            'rear_vertices':i+1,'front_vertices':len(x)-i-1}


def centered_handle_profile(vertices):
    """夹持前凸把手的中央截面，指垫中心对准旋钮轴而不是把手末端。"""
    from scipy.spatial import ConvexHull
    points=np.asarray(vertices,dtype=float)
    down,jaw,_=handle_frame(points)
    verts,faces=points,ConvexHull(points).simplices
    front=float(points[:,0].max())
    # 净空实测允许指垫比旧夹点深入3mm，仍保留底座约1mm以上间隙。
    axial=front-.005
    verts,faces=clip_plane(verts,faces,[1,0,0],axial-.002,True)
    verts,faces=clip_plane(verts,faces,[1,0,0],axial+.002,False)
    verts,faces=clip_plane(verts,faces,down,-.001,True)
    verts,faces=clip_plane(verts,faces,down,.001,False)
    width=float(np.ptp(verts@jaw))*1000.
    tangent=.5*(float(np.max(verts@jaw))+float(np.min(verts@jaw)))
    center=jaw*tangent
    center[0]=axial
    return {'point':center,'jaw':jaw,'down':down,'width_mm':width,'vertices':verts}


def install_center_handle_collision(stage, *, body_path, mesh_path):
    """仅在派生层重建前把手/后底座碰撞，源网格表面和质量保持不变。"""
    from pxr import UsdGeom,UsdPhysics,UsdShade,Sdf
    from valve_feedback import _mesh_vertices_in_body
    body=stage.GetPrimAtPath(body_path);source=stage.GetPrimAtPath(mesh_path)
    if not body or not source or not source.IsA(UsdGeom.Mesh):raise ValueError('缺少旋钮本体或源网格')
    points=_mesh_vertices_in_body(source,body);partition=axial_handle_split(points)
    mesh=UsdGeom.Mesh(source);counts=list(mesh.GetFaceVertexCountsAttr().Get())
    indices=list(mesh.GetFaceVertexIndicesAttr().Get());faces=[];offset=0
    for count in counts:
        polygon=indices[offset:offset+count];offset+=count
        for i in range(1,count-1):faces.append([polygon[0],polygon[i],polygon[i+1]])
    faces=np.asarray(faces,dtype=int)
    material,_=UsdShade.MaterialBindingAPI(source).ComputeBoundMaterial(materialPurpose='physics')
    for old in ('GripCollisionHandle','GripCollisionDial'):
        if stage.GetPrimAtPath(body_path+'/'+old):stage.OverridePrim(body_path+'/'+old).SetActive(False)
    result={}
    for name,upper in [('GripCollisionCenterHandle',True),('GripCollisionBaseDisk',False)]:
        vertices,triangles=clip_plane(points,faces,[1,0,0],partition['split_m'],upper)
        collider=UsdGeom.Mesh.Define(stage,body_path+'/'+name)
        collider.CreatePointsAttr(vertices.astype(np.float32));collider.CreateFaceVertexCountsAttr([3]*len(triangles))
        collider.CreateFaceVertexIndicesAttr(triangles.reshape(-1));collider.CreateSubdivisionSchemeAttr('none')
        collider.CreateVisibilityAttr('invisible');UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(collider.GetPrim()).CreateApproximationAttr('convexHull')
        collider.GetPrim().AddAppliedSchema('PhysxCollisionAPI')
        collider.GetPrim().CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float).Set(.0003)
        collider.GetPrim().CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float).Set(0.)
        if material:UsdShade.MaterialBindingAPI.Apply(collider.GetPrim()).Bind(material,materialPurpose='physics')
        result[name]={'triangles':len(triangles),'min_m':vertices.min(0).tolist(),'max_m':vertices.max(0).tolist()}
    UsdPhysics.CollisionAPI(source).CreateCollisionEnabledAttr(False)
    body.SetCustomDataByKey('robot_grasp_collision_revision','axial_center_handle_v1')
    return {'partition':partition,'parts':result,'source_visual_unchanged':True,'mass_and_drives_unchanged':True}
