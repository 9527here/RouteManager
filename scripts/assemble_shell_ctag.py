"""将既有人形CTAG2F120装到新外壳版，必须在SimulationApp初始化后调用build。"""
import hashlib
import json
from pathlib import Path


def build(source, donor, output):
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    source, donor, output = map(Path, (source, donor, output))
    output.mkdir(parents=True, exist_ok=True)
    src = Usd.Stage.Open(str(source))
    src.GetDefaultPrim().GetVariantSet('Physics').SetVariantSelection('physx')
    old = Usd.Stage.Open(str(donor))
    dependencies={}
    for source_stage in (src,old):
        for layer in source_stage.GetUsedLayers():
            p=Path(layer.realPath) if layer.realPath else None
            if p and p.is_file():
                dependencies[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
    # 展开实例再复制子树，避免携带指向旧机器人原型/材质的悬空引用。
    def inline(stage):
        while True:
            instances = [p for p in stage.Traverse() if p.IsInstance()]
            if not instances:
                break
            for prim in instances:
                prim.SetInstanceable(False)
        return Usd.Stage.Open(stage.Flatten())
    result, old = inline(src), inline(old)
    root = str(result.GetDefaultPrim().GetPath())
    all_old = list(old.Traverse())
    old_layer = old.GetRootLayer()
    dst_layer = result.GetRootLayer()
    mapping = {}
    grafts = []
    removed = []
    for side, link, sign in [('left', 'Z6', 1.), ('right', 'Y6', -1.)]:
        wrist = next(p for p in result.Traverse()
                     if p.GetName() == link and p.HasAPI(UsdPhysics.RigidBodyAPI))
        old_wrist = next(p for p in all_old if p.GetName() == side+'_arm_6_link')
        grip = next(p for p in old_wrist.GetChildren() if p.GetName() == side+'_gripper_base_link')
        dst = str(wrist.GetPath().AppendChild(grip.GetName()))
        mapping[str(old_wrist.GetPath())] = str(wrist.GetPath())
        mapping[str(grip.GetPath())] = dst
        Sdf.CopySpec(old_layer, grip.GetPath(), dst_layer, Sdf.Path(dst))
        # CAD输出法兰端面实测为y=±67mm；相机在-x侧，双指沿z张开。
        # 旧RM65的法兰帧原点不能直接搬来（新CAD的第六轴帧还在腕内）。
        matrix = Gf.Matrix4d(1.)
        matrix.SetRow(0, Gf.Vec4d(0, 0, -sign, 0))
        matrix.SetRow(1, Gf.Vec4d(-1, 0, 0, 0))
        matrix.SetRow(2, Gf.Vec4d(0, sign, 0, 0))
        matrix.SetRow(3, Gf.Vec4d(0, sign*.067, 0, 1))
        xf = UsdGeom.Xformable(result.GetPrimAtPath(dst))
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(matrix)
        grafts.append({'side': side, 'wrist': str(wrist.GetPath()), 'gripper': dst,
                       'mount_matrix_row_vectors': np.array(matrix).tolist()})

        # 只去掉原夹爪转接盘这一连通件；相机、腕壳和原生输出法兰均保留。
        # 该件端面半径37.5mm，卡耳伸到89.5mm；按连通拓扑识别而非裁平整个腕。
        for p in Usd.PrimRange(wrist):
            if not p.IsA(UsdGeom.Mesh) or str(p.GetPath()).startswith(dst):
                continue
            mesh = UsdGeom.Mesh(p)
            vertices = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
            counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
            indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
            if len(counts) != 117146:
                continue
            assert np.all(counts == 3)
            faces = indices.reshape(-1, 3)
            # USD转换把同一点拆成法线缝顶点，按0.1微米焊接仅用于连通识别。
            import scipy.sparse as sp
            from scipy.sparse.csgraph import connected_components
            _, welded = np.unique(np.round(vertices,7),axis=0,return_inverse=True)
            welded_faces = welded[faces]
            edges = np.concatenate((welded_faces[:,[0,1]],welded_faces[:,[1,2]],welded_faces[:,[2,0]]))
            graph = sp.coo_matrix((np.ones(len(edges)), (edges[:,0],edges[:,1])),
                                  shape=(welded.max()+1,welded.max()+1)).tocsr()
            _, labels = connected_components(graph, directed=False)
            remove = np.zeros(len(faces),dtype=bool)
            matched = []
            for component in np.unique(labels):
                mask = labels[welded_faces[:,0]] == component
                if not 2300 <= mask.sum() <= 2400:
                    continue
                points = vertices[np.unique(faces[mask])]
                lo, hi = points.min(0), points.max(0)
                if (abs(np.max(np.abs(points[:,1]))-.0895)<1e-6
                        and abs(lo[2]+.0375)<1e-6 and abs(hi[2]-.0375)<1e-6):
                    remove |= mask
                    matched.append(int(component))
            assert len(matched)==1, '未唯一识别旧转接盘：'+str(p.GetPath())
            keep = ~remove
            kept_faces=faces[keep]
            used=np.unique(kept_faces)
            remap=np.full(len(vertices),-1,dtype=np.int64)
            remap[used]=np.arange(len(used))
            kept_points=vertices[used]
            # 凸包烹饪可能读取未被三角形引用的点，必须连同废顶点一起剔除。
            mesh.GetPointsAttr().Set(kept_points.tolist())
            mesh.GetExtentAttr().Set([kept_points.min(0).tolist(),kept_points.max(0).tolist()])
            mesh.GetFaceVertexCountsAttr().Set(counts[keep].tolist())
            mesh.GetFaceVertexIndicesAttr().Set(remap[kept_faces].ravel().tolist())
            normals = mesh.GetNormalsAttr().Get()
            if normals is not None and len(normals):
                n = np.asarray(normals)
                if mesh.GetNormalsInterpolation() == 'faceVarying':
                    mesh.GetNormalsAttr().Set(n.reshape(-1,3,3)[keep].reshape(-1,3).tolist())
                elif mesh.GetNormalsInterpolation() == 'uniform':
                    mesh.GetNormalsAttr().Set(n[keep].tolist())
                elif mesh.GetNormalsInterpolation() in ('vertex','varying'):
                    mesh.GetNormalsAttr().Set(n[used].tolist())
            for pv in UsdGeom.PrimvarsAPI(mesh).GetPrimvars():
                if pv.GetInterpolation() == 'uniform':
                    attr=pv.GetIndicesAttr() if pv.IsIndexed() else pv.GetAttr()
                    arr=np.asarray(attr.Get())
                    if len(arr)==len(faces):
                        attr.Set(arr[keep].tolist())
                    continue
                if pv.GetInterpolation() in ('vertex','varying'):
                    attr=pv.GetIndicesAttr() if pv.IsIndexed() else pv.GetAttr()
                    arr=np.asarray(attr.Get())
                    if len(arr)==len(vertices):
                        attr.Set(arr[used].tolist())
                    continue
                if pv.GetInterpolation() != 'faceVarying':
                    continue
                attr = pv.GetIndicesAttr() if pv.IsIndexed() else pv.GetAttr()
                arr = np.asarray(attr.Get())
                if len(arr)==len(faces)*3:
                    attr.Set(arr.reshape((len(faces),3)+arr.shape[1:])[keep].reshape((-1,)+arr.shape[1:]).tolist())
            removed.append({'path':str(p.GetPath()),'triangles_removed':int(remove.sum()),
                            'unused_vertices_removed':int(len(vertices)-len(used))})

    material_paths = {}
    copied_joints = []
    for p in all_old:
        if not p.IsA(UsdPhysics.Joint):
            continue
        n=p.GetName()
        if not any(n.startswith(s+'_gripper_') or n==s+'_arm_6_to_gripper_joint'
                   for s in ('left','right')):
            continue
        dst=root+'/Physics/'+n
        Sdf.CopySpec(old_layer,p.GetPath(),dst_layer,Sdf.Path(dst))
        copied_joints.append(dst)
    for prim in list(result.Traverse()):
        if not ('_gripper_' in str(prim.GetPath()) or str(prim.GetPath()) in copied_joints):
            continue
        for rel in prim.GetRelationships():
            targets=[]
            for target in rel.GetTargets():
                mapped=None
                for before,after in sorted(mapping.items(),key=lambda x:-len(x[0])):
                    if target.HasPrefix(Sdf.Path(before)):
                        mapped=target.ReplacePrefix(Sdf.Path(before),Sdf.Path(after));break
                target_prim=old.GetPrimAtPath(target)
                if mapped is None and target_prim and target_prim.IsA(UsdShade.Material):
                    key=str(target)
                    if key not in material_paths:
                        new_mat=root+'/GripperMaterials/'+target.name
                        result.DefinePrim(root+'/GripperMaterials','Scope')
                        Sdf.CopySpec(old_layer,target,dst_layer,Sdf.Path(new_mat))
                        material_paths[key]=new_mat
                    mapped=Sdf.Path(material_paths[key])
                if mapped is None:
                    mapped=target
                targets.append(mapped)
            rel.SetTargets(targets)
    for graft in grafts:
        side=graft['side']
        j=UsdPhysics.Joint(result.GetPrimAtPath(root+'/Physics/'+side+'_arm_6_to_gripper_joint'))
        m=Gf.Matrix4d(graft['mount_matrix_row_vectors'])
        j.GetLocalPos0Attr().Set(Gf.Vec3f(m.ExtractTranslation()))
        q=m.ExtractRotationQuat()
        j.GetLocalRot0Attr().Set(Gf.Quatf(q.GetReal(),Gf.Vec3f(q.GetImaginary())))
        j.GetLocalPos1Attr().Set(Gf.Vec3f(0))
        j.GetLocalRot1Attr().Set(Gf.Quatf(1))
    for prim in result.Traverse():
        if 'NewtonMimicAPI' in prim.GetAppliedSchemas():
            prim.RemoveAPI('NewtonMimicAPI')
    roots=[str(p.GetPath()) for p in result.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    assert len(roots)==1, roots
    bodies={str(p.GetPath()) for p in result.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    joints=[p for p in result.Traverse() if p.IsA(UsdPhysics.Joint)]
    for p in joints:
        j=UsdPhysics.Joint(p)
        for target in j.GetBody0Rel().GetTargets()+j.GetBody1Rel().GetTargets():
            # 源转换器把世界固定端写成顶层非刚体Xform，USD会按静态端处理。
            world_anchor=(p.GetName()=='root_joint' and str(target)==root
                          and p.IsA(UsdPhysics.FixedJoint))
            assert str(target) in bodies or world_anchor, (str(p.GetPath()),str(target))
    from usd.schema.isaac.robot_schema import ApplyRobotAPI, Attributes
    from usd.schema.isaac.robot_schema.utils import PopulateRobotSchemaFromArticulation
    ApplyRobotAPI(result.GetDefaultPrim())
    result.GetDefaultPrim().GetAttribute(Attributes.ROBOT_TYPE.name).Set('Humanoid')
    PopulateRobotSchemaFromArticulation(result,result.GetDefaultPrim(),result.GetDefaultPrim())
    # 保留源关节名；这里没有把新模型冒充旧模型，避免误用旧home/IK表。
    path=output/'URDF20261112_ctag2f120.usdc'
    result.SetDefaultPrim(result.GetPrimAtPath(root))
    result.GetRootLayer().Export(str(path))
    entry=output/'URDF20261112_ctag2f120.usda'
    entry.write_text('#usda 1.0\n(\n    defaultPrim = "'+result.GetDefaultPrim().GetName()
        +'"\n    metersPerUnit = 1\n    upAxis = "Z"\n)\n\ndef Xform "'
        +result.GetDefaultPrim().GetName()+'" (\n    prepend references = @./'
        +path.name+'@\n)\n{\n}\n')
    report={'source':str(source),'donor':str(donor),'output':str(path),
        'entry':str(entry),
        'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
        'donor_sha256':hashlib.sha256(donor.read_bytes()).hexdigest(),
        'input_layers_sha256':dependencies,
        'output_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
        'articulation_roots':roots,'rigid_bodies':len(bodies),'joints':len(joints),
        'grafts':grafts,'removed_adapter_geometry':removed,
        'camera_policy':'保留新CAD的腕相机几何；不额外叠加旧相机，不新增常驻渲染产品',
        'inertia_policy':'新腕质量/惯量沿用源文件，未推定转接盘质量；动力学精度待实测',
        'control_policy':'24夹爪DOF沿用旧USD驱动与软件mimic；新机身/双臂仍为新源命名和参数'}
    (output/'assembly.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    return report


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description='给外壳版人形拼接已验证CTAG2F120')
    parser.add_argument('--source',required=True,type=Path)
    parser.add_argument('--donor',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'width':1280,'height':960,'renderer':'RayTracedLighting'})
    try:
        print(json.dumps(build(args.source,args.donor,args.output),ensure_ascii=False,indent=2))
    finally:
        app.close()
