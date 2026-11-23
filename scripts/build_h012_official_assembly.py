"""以官方RM65六轴链替换CAD手臂，并将本体/工具/相机/雷达拆成相对引用组件。"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import traceback
import xml.etree.ElementTree as ET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--official-urdf', required=True, type=Path)
    parser.add_argument('--structure', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'components').mkdir(exist_ok=True)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'hide_ui': True, 'width': 1280, 'height': 720,
                         'disable_viewport_updates': True,
                         'extra_args': ['--/app/renderer/enabled=false']})
    try:
        build(args)
    except Exception:
        (args.output.parent / 'work' / 'build_failure.txt').write_text(traceback.format_exc())
        raise
    finally:
        app.close()


def build(args):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, Sdf, Gf, Vt
    from usd.schema.isaac.robot_schema import ApplyLinkAPI, ApplyJointAPI, ApplySiteAPI

    out = args.output
    work = out.parent / 'work'
    work.mkdir(exist_ok=True)
    urdf = ET.parse(args.official_urdf).getroot()
    structure_file = args.structure / 'urdf/URDF.urdf'
    structure = ET.parse(structure_file).getroot()
    src = Usd.Stage.Open(str(args.source / 'humanoid_robot.usd'))
    srcroot = next(p for p in src.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
    sr = str(srcroot.GetPath())
    cache = UsdGeom.XformCache()
    bodies = {p.GetName(): p for p in src.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    joints = {p.GetName(): p for p in src.Traverse() if p.IsA(UsdPhysics.Joint)}
    home = dict(zip(srcroot.GetAttribute('routeManager:homeJointNames').Get(),
                    srcroot.GetAttribute('routeManager:homeJointPositions').Get()))
    # 官方初态保持原前伸姿态，消除上次物理读回带入的微小角度残差。
    for side, q in [('right', [90, -90, 0, -90, 90, -180]),
                    ('left', [90, 90, 0, 90, -90, 0])]:
        home.update({f'{side}_arm_{i}_joint': math.radians(v) for i, v in enumerate(q, 1)})

    def sha(path):
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()

    def matrix(xyz=(0, 0, 0), rpy=(0, 0, 0)):
        t = np.eye(4)
        t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
        t[:3, 3] = xyz
        return t

    def origin(element):
        if element is None:
            return np.eye(4)
        return matrix([float(v) for v in element.get('xyz', '0 0 0').split()],
                      [float(v) for v in element.get('rpy', '0 0 0').split()])

    def pose(prim):
        return np.asarray(UsdGeom.Xformable(prim).GetLocalTransformation()).T

    def set_pose(prim, t):
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.MakeMatrixXform().Set(Gf.Matrix4d(t.T.tolist()))

    def attr(prim, name, typ, value):
        prim.CreateAttribute(name, typ, custom=True).Set(value)

    def new_stage(path, name, typ='Xform'):
        # 所有独立组件以米/Z向上建立，装配不依赖机器上的绝对路径。
        s = Usd.Stage.CreateNew(str(path))
        p = s.DefinePrim('/' + name, typ)
        s.SetDefaultPrim(p)
        UsdGeom.SetStageMetersPerUnit(s, 1.)
        UsdGeom.SetStageUpAxis(s, 'Z')
        s.SetMetadata('kilogramsPerUnit', 1.)
        return s, p

    def remap(value, mapping):
        text = str(value)
        for old, new in sorted(mapping.items(), key=lambda row: len(row[0]), reverse=True):
            if text == old or text.startswith(old + '/') or text.startswith(old + '.'):
                return new + text[len(old):]
        return text

    def remap_properties(stage, mapping):
        for p in stage.TraverseAll():
            for a in p.GetAttributes():
                cons = a.GetConnections()
                if cons:
                    a.SetConnections([Sdf.Path(remap(t, mapping)) for t in cons])
                if not a.HasAuthoredValueOpinion():
                    continue
                value = a.Get()
                typ = str(a.GetTypeName())
                if typ in ('string', 'token') and isinstance(value, str):
                    new = remap(value, mapping)
                    if new != value:
                        a.Set(new)
                elif typ in ('token[]', 'string[]') and value is not None:
                    new = [remap(v, mapping) for v in value]
                    if new != list(value):
                        a.Set(new)
            for rel in p.GetRelationships():
                ts = rel.GetTargets()
                if ts:
                    rel.SetTargets([Sdf.Path(remap(t, mapping)) for t in ts])

    def copy_spec(stage, old, new, source=src):
        parent = str(Sdf.Path(new).GetParentPath())
        if parent != '/':
            stage.DefinePrim(parent, 'Xform')
        assert Sdf.CopySpec(source.GetRootLayer(), old, stage.GetRootLayer(), new)

    def copy_looks(stage, rootpath):
        # 前序扁平USD的材质并非都位于根Looks；按真实绑定目标复制，不能猜目录。
        material_map = {}
        for index, source_material in enumerate(p for p in src.Traverse() if p.IsA(UsdShade.Material)):
            old = str(source_material.GetPath())
            new = rootpath + '/Looks/' + source_material.GetName() + '_' + str(index)
            copy_spec(stage, old, new)
            material_map[old] = new
        remap_properties(stage, material_map)

    def mass_from_urdf(prim, link):
        inertial = link.find('inertial')
        m = float(inertial.find('mass').get('value'))
        com = origin(inertial.find('origin'))
        values = inertial.find('inertia').attrib
        tensor = np.array([[float(values['ixx']), float(values['ixy']), float(values['ixz'])],
                           [float(values['ixy']), float(values['iyy']), float(values['iyz'])],
                           [float(values['ixz']), float(values['iyz']), float(values['izz'])]])
        tensor = com[:3, :3] @ tensor @ com[:3, :3].T
        set_mass(prim, m, com[:3, 3], tensor)

    def set_mass(prim, m, com, tensor):
        eig, axes = np.linalg.eigh(tensor)
        assert m > 0 and min(eig) > 0, (str(prim.GetPath()), m, eig)
        if np.linalg.det(axes) < 0:
            axes[:, 0] *= -1
        q = Rotation.from_matrix(axes).as_quat()
        api = UsdPhysics.MassAPI.Apply(prim)
        api.CreateMassAttr(m)
        api.CreateCenterOfMassAttr(Gf.Vec3f(*com))
        api.CreateDiagonalInertiaAttr(Gf.Vec3f(*eig))
        api.CreatePrincipalAxesAttr(Gf.Quatf(q[3], Gf.Vec3f(*q[:3])))

    def apply_custom_wrist_mass(prim, side):
        # 只在总装覆盖含定制腕盖/相机的聚合物性，裸RM65组件保留全部官方惯量。
        oldmass = UsdPhysics.MassAPI(bodies[side + '_arm_6_link'])
        qo = oldmass.GetPrincipalAxesAttr().Get()
        r = Rotation.from_quat(list(qo.GetImaginary()) + [qo.GetReal()]).as_matrix()
        tensor = r @ np.diag(oldmass.GetDiagonalInertiaAttr().Get()) @ r.T
        f = np.linalg.inv(flange[side])
        com = f[:3, :3] @ np.array(oldmass.GetCenterOfMassAttr().Get()) + f[:3, 3]
        set_mass(prim, float(oldmass.GetMassAttr().Get()), com, f[:3, :3] @ tensor @ f[:3, :3].T)
        attr(prim, 'assembly:massSource', Sdf.ValueTypeNames.String,
             'assembly override: CAD aggregate of custom wrist shell/camera/flange; remove with custom camera to restore bare RM65')
        attr(prim, 'assembly:bareOfficialMassKg', Sdf.ValueTypeNames.Double, .14434)

    def read_stl(path):
        # 厂家网格均为二进制STL，直接读三角形避免第三方网格包改变拓扑。
        with Path(path).open('rb') as stream:
            stream.read(80)
            n = int.from_bytes(stream.read(4), 'little')
            data = np.fromfile(stream, dtype=np.dtype([('n', '<f4', (3,)),
                                                       ('v', '<f4', (3, 3)), ('a', '<u2')]), count=n)
        assert len(data) == n and Path(path).stat().st_size == 84 + n * 50
        return data['v'].reshape(-1, 3).copy(), data['n'].copy()

    def mesh(stage, path, points, normals, material=None, collision=False):
        p = UsdGeom.Mesh.Define(stage, path)
        n = len(points) // 3
        p.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
        p.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(n, 3, np.int32)))
        p.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(n * 3, dtype=np.int32)))
        p.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals.astype(np.float32)))
        p.SetNormalsInterpolation('uniform')
        p.CreateSubdivisionSchemeAttr('none')
        p.CreateExtentAttr([Gf.Vec3f(*points.min(axis=0).tolist()), Gf.Vec3f(*points.max(axis=0).tolist())])
        if material:
            UsdShade.MaterialBindingAPI.Apply(p.GetPrim()).Bind(material)
        if collision:
            UsdPhysics.CollisionAPI.Apply(p.GetPrim()).CreateCollisionEnabledAttr(True)
            UsdPhysics.MeshCollisionAPI.Apply(p.GetPrim()).CreateApproximationAttr('convexHull')
            p.CreateVisibilityAttr('invisible')
            p.CreatePurposeAttr('guide')
            PhysxSchema.PhysxCollisionAPI.Apply(p.GetPrim()).CreateContactOffsetAttr(.002)
        return p

    def material(stage, path, color, metallic=0., roughness=.28):
        m = UsdShade.Material.Define(stage, path)
        sh = UsdShade.Shader.Define(stage, path + '/PreviewSurface')
        sh.CreateIdAttr('UsdPreviewSurface')
        sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
        sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
        return m

    def joint_frames(j, a, b=np.eye(4)):
        for side, t in [(0, a), (1, b)]:
            q = Rotation.from_matrix(t[:3, :3]).as_quat()
            getattr(j, f'CreateLocalPos{side}Attr')(Gf.Vec3f(*t[:3, 3]))
            getattr(j, f'CreateLocalRot{side}Attr')(Gf.Quatf(q[3], Gf.Vec3f(*q[:3])))

    def old_joint_pose(prim):
        j = UsdPhysics.Joint(prim)
        def t(pos, q):
            v = np.eye(4)
            v[:3, :3] = Rotation.from_quat(list(q.GetImaginary()) + [q.GetReal()]).as_matrix()
            v[:3, 3] = pos
            return v
        return (t(j.GetLocalPos0Attr().Get(), j.GetLocalRot0Attr().Get()),
                t(j.GetLocalPos1Attr().Get(), j.GetLocalRot1Attr().Get()))

    # 此变换由两个底座网格、安装端面及厂家法兰定位孔交叉确定；不从目标姿态拟合。
    align = {'right': np.array([[-1, 0, 0, 0], [0, 0, -1, .002],
                               [0, -1, 0, 0], [0, 0, 0, 1.]]),
             'left': np.array([[-1, 0, 0, 0], [0, 0, 1, -.002],
                              [0, 1, 0, 0], [0, 0, 0, 1.]])}
    flange = {'right': matrix((0, -.067, 0), (math.pi / 2, 0, 0)),
              'left': matrix((0, .067, 0), (-math.pi / 2, 0, 0))}
    report = {'status': 'building', 'official_urdf': str(args.official_urdf),
              'official_urdf_sha256': sha(args.official_urdf),
              'structure_urdf_sha256': sha(structure_file),
              'source_usd_sha256': sha(args.source / 'humanoid_robot.usd'),
              'controller_sign_map': [1] * 6, 'former_CAD_sign_map': [1, 1, 1, -1, 1, -1],
              'arms': {}, 'mounts': {}, 'components': [], 'lidars': []}
    joint_path_map = {}
    official_kinematics = []
    for i in range(1, 7):
        j = urdf.find(f"joint[@name='joint_{i}']")
        official_kinematics.append((j, origin(j.find('origin'))))

    for side in ['right', 'left']:
        basepath = str(bodies[side + '_arm_base_link'].GetPath())
        endpath = str(bodies[side + '_arm_6_link'].GetPath())
        grippath = str(bodies[side + '_gripper_link'].GetPath())
        shoulder_a, shoulder_b = old_joint_pose(joints[f'torso_to_{side}_arm_joint'])
        shoulder = shoulder_a @ np.linalg.inv(shoulder_b) @ align[side]
        grip_old_a, grip_old_b = old_joint_pose(joints[f'{side}_arm_to_gripper_joint'])
        gripmount = np.linalg.inv(flange[side]) @ grip_old_a @ np.linalg.inv(grip_old_b)
        report['mounts'][side] = {'torso_from_official_base': shoulder.tolist(),
                                  'CAD_base_from_official_base': align[side].tolist(),
                                  'former_CAD_arm6_from_flange': flange[side].tolist(),
                                  'flange_from_gripper': gripmount.tolist()}

        path = out / 'components' / f'rm65_{side}.usd'
        s, root = new_stage(path, side + '_arm_base_link')
        rp = str(root.GetPath())
        white = material(s, rp + '/Looks/ArmWhite', (.78, .79, .80), .05, .22)
        silver = material(s, rp + '/Looks/FlangeMetal', (.58, .60, .63), .8, .2)
        attr(root, 'assembly:sourceUrdfSha256', Sdf.ValueTypeNames.String, report['official_urdf_sha256'])
        attr(root, 'assembly:angleConvention', Sdf.ValueTypeNames.String, 'RM65 joint_1..joint_6, radians, no sign/zero offset')
        parent = root
        for i in range(7):
            name = 'base_link' if i == 0 else f'link_{i}'
            p = root if i == 0 else UsdGeom.Xform.Define(s, parent.GetPath().AppendChild(f'{side}_arm_{i}_link')).GetPrim()
            if i:
                o = official_kinematics[i - 1][1]
                q = home[f'{side}_arm_{i}_joint']
                t = o @ matrix(rpy=(0, 0, q))
                set_pose(p, t)
            else:
                set_pose(p, np.eye(4))
            UsdPhysics.RigidBodyAPI.Apply(p)
            ApplyLinkAPI(p)
            mass_from_urdf(p, urdf.find(f"link[@name='{name}']"))
            meshfile = args.official_urdf.parent.parent / 'meshes' / (name + '.STL')
            points, normals = read_stl(meshfile)
            mesh(s, str(p.GetPath()) + '/visual', points, normals, silver if i == 6 else white)
            mesh(s, str(p.GetPath()) + '/collision', points, normals, collision=True)
            attr(p, 'assembly:officialLinkName', Sdf.ValueTypeNames.Token, name)
            if i:
                jxml, o = official_kinematics[i - 1]
                jp = rp + '/Joints/' + f'{side}_arm_{i}_joint'
                j = UsdPhysics.RevoluteJoint.Define(s, jp)
                j.CreateBody0Rel().SetTargets([parent.GetPath()])
                j.CreateBody1Rel().SetTargets([p.GetPath()])
                j.CreateAxisAttr('Z')
                joint_frames(j, o)
                limit = jxml.find('limit')
                j.CreateLowerLimitAttr(math.degrees(float(limit.get('lower'))))
                j.CreateUpperLimitAttr(math.degrees(float(limit.get('upper'))))
                old = joints[f'{side}_arm_{i}_joint']
                drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), 'angular')
                drive.CreateTypeAttr('force')
                for field in ['Stiffness', 'Damping']:
                    v = old.GetAttribute('drive:angular:physics:' + field.lower()).Get()
                    getattr(drive, 'Create' + field + 'Attr')(float(v))
                drive.CreateMaxForceAttr(float(limit.get('effort')))
                drive.CreateTargetPositionAttr(math.degrees(home[f'{side}_arm_{i}_joint']))
                drive.CreateTargetVelocityAttr(0.)
                state = PhysxSchema.JointStateAPI.Apply(j.GetPrim(), 'angular')
                state.CreatePositionAttr(math.degrees(home[f'{side}_arm_{i}_joint']))
                state.CreateVelocityAttr(0.)
                physx = PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
                physx.CreateMaxJointVelocityAttr(math.degrees(float(limit.get('velocity'))))
                ApplyJointAPI(j.GetPrim())
                attr(j.GetPrim(), 'routeManager:homePosition', Sdf.ValueTypeNames.Double, home[f'{side}_arm_{i}_joint'])
                attr(j.GetPrim(), 'urdf:limit:effort', Sdf.ValueTypeNames.Float, float(limit.get('effort')))
                joint_path_map[str(old.GetPath())] = basepath + '/Joints/' + f'{side}_arm_{i}_joint'
            parent = p
        attr(parent, 'routeManager:flangeFrame', Sdf.ValueTypeNames.Matrix4d, Gf.Matrix4d(1.))
        attr(parent, 'routeManager:calibrationTcpDefinition', Sdf.ValueTypeNames.String,
             'official RM65 link_6 origin = flange = calibration TCP; closed-pad grasp TCP is separate')
        root.SetDisplayName(side + '_arm_base_link')
        s.GetRootLayer().Save()
        report['components'].append(str(path.relative_to(out)))
        report['arms'][side] = {'home_rad': [home[f'{side}_arm_{i}_joint'] for i in range(1, 7)],
                                'source_joint_origin_and_axes_unchanged': True,
                                'force_limits_Nm': [float(j.find('limit').get('effort')) for j, _ in official_kinematics]}

        path = out / 'components' / f'ctag2f120_{side}.usd'
        g, groot = new_stage(path, side + '_gripper_link')
        gp = str(groot.GetPath())
        copy_spec(g, grippath, gp)
        set_pose(g.GetPrimAtPath(gp), np.eye(4))
        copy_looks(g, gp)
        mappings = {grippath: gp, sr + '/Looks': gp + '/Looks'}
        for n, old in joints.items():
            if not n.startswith(side + '_gripper'):
                continue
            target = gp + '/Joints/' + n
            copy_spec(g, str(old.GetPath()), target)
            mappings[str(old.GetPath())] = target
            joint_path_map[str(old.GetPath())] = grippath + '/Joints/' + n
        remap_properties(g, mappings)
        for p in g.Traverse():
            for r in p.GetRelationships():
                targets = r.GetTargets()
                if targets:
                    r.SetTargets([t for t in targets if g.GetPrimAtPath(t.GetPrimPath())])
        g.GetRootLayer().Save()
        report['components'].append(str(path.relative_to(out)))

        path = out / 'components' / f'd435_wrist_{side}.usd'
        c, croot = new_stage(path, 'WristCamera')
        cp = str(croot.GetPath())
        set_pose(croot, np.eye(4))
        housing = UsdGeom.Xform.Define(c, cp + '/Housing').GetPrim()
        set_pose(housing, np.linalg.inv(flange[side]))
        for name in [side + '_arm_6_visual', side + '_arm_6_collision']:
            copy_spec(c, endpath + '/' + name, cp + '/Housing/' + name)
        copy_spec(c, endpath + '/Sensors', cp + '/Sensors')
        # 原Sensors下面还有Scope分组，Camera并非直接子节点；在共同父Xform换坐标。
        sensor_group = c.GetPrimAtPath(cp + '/Sensors')
        sensor_group.SetTypeName('Xform')
        set_pose(sensor_group, np.linalg.inv(flange[side]))
        for child in Usd.PrimRange(sensor_group):
            if child.IsA(UsdGeom.Camera):
                if child.HasAttribute('routeManager:arm6ToFlange'):
                    child.GetAttribute('routeManager:arm6ToFlange').Set(Gf.Matrix4d(1.))
                attr(child, 'assembly:parentFrame', Sdf.ValueTypeNames.Token, side + '_arm_6_link')
        copy_looks(c, cp)
        remap_properties(c, {endpath + '/Sensors': cp + '/Sensors', sr + '/Looks': cp + '/Looks'})
        attr(croot, 'assembly:mountFrame', Sdf.ValueTypeNames.String, 'RM65 official link_6 / flange')
        attr(croot, 'assembly:customWristCover', Sdf.ValueTypeNames.String,
             'custom CAD wrist camera cover replaces stock link_6 visual/collider in the assembled robot')
        c.GetRootLayer().Save()
        report['components'].append(str(path.relative_to(out)))

    lidar_names = {'LD1': 'right_obstacle_laser_mount_frame', 'LD2': 'front_lidar_mount_frame',
                   'LD3': 'left_obstacle_laser_mount_frame', 'LD4': 'rear_lidar_mount_frame'}
    path = out / 'components/lidar_mounts.usd'
    ls, lr = new_stage(path, 'Lidars')
    grey = material(ls, '/Lidars/Looks/SensorMetal', (.24, .25, .27), .55, .25)
    for code, name in lidar_names.items():
        xml = next(j for j in structure.findall('joint') if j.find('child').get('link') == code)
        t = origin(xml.find('origin'))
        p = UsdGeom.Xform.Define(ls, '/Lidars/' + name).GetPrim()
        set_pose(p, t)
        linkxml = structure.find(f"link[@name='{code}']")
        points, normals = read_stl(args.structure / 'meshes' / (code + '.STL'))
        mesh(ls, str(p.GetPath()) + '/visual', points, normals, grey)
        mesh(ls, str(p.GetPath()) + '/collision', points, normals, collision=True)
        attr(p, 'assembly:sourceCadLink', Sdf.ValueTypeNames.Token, code)
        attr(p, 'assembly:frameDefinition', Sdf.ValueTypeNames.String,
             'CAD mounting frame; measurement origin/axes not supplied; no inferred point-cloud frame')
        attr(p, 'assembly:cadMassKg', Sdf.ValueTypeNames.Double, float(linkxml.find('inertial/mass').get('value')))
        report['lidars'].append({'name': name, 'code': code, 'parent': 'base_link',
                                  'matrix_base_from_mount': t.tolist(), 'triangles': len(points) // 3})
    ls.GetRootLayer().Save()
    report['components'].append(str(path.relative_to(out)))

    # 组装入口和纯本体分离；本体仍采用已验限位/碰撞/底盘，不重导原始大限位。
    for filename, bodyfile in [('humanoid_robot.usd', 'body.usd'),
                                ('humanoid_dual_arms.usd', 'dual_arm_carrier.usd')]:
        original = Usd.Stage.Open(str(args.source / filename))
        rr = next(p for p in original.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
        rootpath = str(rr.GetPath())
        bodypath = out / 'components' / bodyfile
        bs, br = new_stage(bodypath, 'H012Body')
        copy_spec(bs, rootpath, '/H012Body', original)
        remap_properties(bs, {rootpath: '/H012Body'})
        bbs = {p.GetName(): p for p in bs.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
        for side in ['left', 'right']:
            bs.RemovePrim(bbs[side + '_arm_base_link'].GetPath())
        for p in list(bs.Traverse()):
            if p.IsA(UsdPhysics.Joint) and ('_arm_' in p.GetName() or '_gripper' in p.GetName()):
                bs.RemovePrim(p.GetPath())
        bs.RemovePrim('/H012Body/ROS2')
        # 这些是整机语义，不应在可替换的纯本体里留下跨组件悬空关系。
        for p in bs.Traverse():
            for r in p.GetRelationships():
                if any(not bs.GetPrimAtPath(t.GetPrimPath()) for t in r.GetTargets()):
                    r.SetTargets([t for t in r.GetTargets() if bs.GetPrimAtPath(t.GetPrimPath())])
        if filename == 'humanoid_robot.usd':
            points, normals = read_stl(args.structure / 'meshes/base_link.STL')
            for p in list(bs.Traverse()):
                if not p:
                    continue
                if p.GetName() in ('base_visual_mesh', 'base_collision_mesh'):
                    old = UsdGeom.Mesh(p)
                    # 旧灰色在面子集上；新网格面号不同，统一绑定原机身灰而不沿用旧面号。
                    if p.GetName() == 'base_visual_mesh':
                        for subset in p.GetChildren():
                            if subset.GetName() == 'chassis_surface':
                                mat, _ = UsdShade.MaterialBindingAPI(subset).ComputeBoundMaterial()
                                if mat:
                                    UsdShade.MaterialBindingAPI.Apply(p).Bind(mat)
                    old.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
                    old.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(points)//3, 3, np.int32)))
                    old.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(len(points), dtype=np.int32)))
                    old.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals.astype(np.float32)))
                    old.SetNormalsInterpolation('uniform')
                    primvars = UsdGeom.PrimvarsAPI(p)
                    for pv in list(primvars.GetPrimvars()):
                        pvname = str(pv.GetPrimvarName())
                        if pvname in ('normal', 'normals'):
                            pv.Set(Vt.Vec3fArray.FromNumpy(normals.astype(np.float32)))
                            pv.SetInterpolation('uniform')
                            if p.HasAttribute('primvars:' + pvname + ':indices'):
                                p.RemoveProperty('primvars:' + pvname + ':indices')
                        elif pvname in ('h012_st', 'ld_st'):
                            # 旧红色轮廓贴图的UV按旧面号生成；当前机身统一灰，不沿用无效UV。
                            primvars.RemovePrimvar(pvname)
                    old.CreateExtentAttr([Gf.Vec3f(*points.min(axis=0).tolist()), Gf.Vec3f(*points.max(axis=0).tolist())])
                    for child in p.GetChildren():
                        if child.IsA(UsdGeom.Subset):
                            bs.RemovePrim(child.GetPath())
        bs.GetRootLayer().Save()
        report['components'].append(str(bodypath.relative_to(out)))

        s = Usd.Stage.CreateNew(str(out / filename))
        # 原场景光照、地面、PhysX频率均保留；只替换机器人装配。
        for p in original.GetPseudoRoot().GetChildren():
            assert Sdf.CopySpec(original.GetRootLayer(), p.GetPath(), s.GetRootLayer(), p.GetPath())
        for key in ['metersPerUnit', 'upAxis', 'kilogramsPerUnit', 'timeCodesPerSecond',
                    'startTimeCode', 'endTimeCode', 'customLayerData']:
            if original.HasAuthoredMetadata(key):
                s.SetMetadata(key, original.GetMetadata(key))
        s.RemovePrim(rootpath)
        robot = UsdGeom.Xform.Define(s, rootpath).GetPrim()
        robot.GetReferences().AddReference('components/' + bodyfile, '/H012Body')
        # 控制契约/整机姿态属于总装，不能仅由本体组件继承，否则换本体会丢失接口。
        for prop in rr.GetProperties():
            if original.GetRootLayer().GetPropertyAtPath(prop.GetPath()):
                assert Sdf.CopySpec(original.GetRootLayer(), prop.GetPath(), s.GetRootLayer(), prop.GetPath())
        robot.SetMetadata('apiSchemas', Sdf.TokenListOp.CreateExplicit(rr.GetAppliedSchemas()))
        s.SetDefaultPrim(s.GetPrimAtPath('/World') if rootpath.startswith('/World/') else robot)
        copy_spec(s, rootpath + '/ROS2', rootpath + '/ROS2', original)
        localbodies = {p.GetName(): p for p in original.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
        localjoints = {p.GetName(): p for p in original.Traverse() if p.IsA(UsdPhysics.Joint)}
        localmap = {}
        for side in ['right', 'left']:
            bp = str(localbodies[side + '_arm_base_link'].GetPath())
            ep = str(localbodies[side + '_arm_6_link'].GetPath())
            gp = str(localbodies[side + '_gripper_link'].GetPath())
            arm = s.DefinePrim(bp, 'Xform')
            arm.GetReferences().AddReference('components/rm65_' + side + '.usd')
            set_pose(arm, np.array(report['mounts'][side]['torso_from_official_base']))
            gripper = s.DefinePrim(gp, 'Xform')
            gripper.GetReferences().AddReference('components/ctag2f120_' + side + '.usd')
            grip = np.array(report['mounts'][side]['flange_from_gripper'])
            set_pose(gripper, grip)
            camera = s.DefinePrim(ep + '/WristCamera', 'Xform')
            camera.GetReferences().AddReference('components/d435_wrist_' + side + '.usd')
            apply_custom_wrist_mass(s.GetPrimAtPath(ep), side)
            # 定制腕盖替代厂家腕盖，不能叠两层相同外壳和碰撞。
            UsdGeom.Imageable(s.GetPrimAtPath(ep + '/visual')).CreateVisibilityAttr('invisible')
            UsdPhysics.CollisionAPI(s.GetPrimAtPath(ep + '/collision')).CreateCollisionEnabledAttr(False)
            for jointname, t in [(f'torso_to_{side}_arm_joint', np.array(report['mounts'][side]['torso_from_official_base'])),
                                  (f'{side}_arm_to_gripper_joint', grip)]:
                old = localjoints[jointname]
                copy_spec(s, str(old.GetPath()), str(old.GetPath()), original)
                joint_frames(UsdPhysics.Joint(s.GetPrimAtPath(old.GetPath())), t)
            for old, new in joint_path_map.items():
                localmap[old.replace(sr, rootpath, 1)] = new.replace(sr, rootpath, 1)
            localmap[ep + '/Sensors'] = ep + '/WristCamera/Sensors'
            for frame in [side + '_flange_frame', side + '_calibration_tcp_frame']:
                site = UsdGeom.Xform.Define(s, ep + '/' + frame).GetPrim()
                set_pose(site, np.eye(4))
                ApplySiteAPI(site)
                attr(site, 'assembly:definition', Sdf.ValueTypeNames.String,
                     'official link_6 origin / flange; calibration TCP has no tool offset')
        remap_properties(s, localmap)
        # 碰撞排除属于装配关系。纯本体不能保留跨组件悬空目标，但整机必须恢复这些关系。
        # 否则底盘+立柱的大凸包会把肩部包在内部，启动后把双臂从默认姿态顶开。
        restored_filters = 0
        for old in original.Traverse():
            if not old.HasAPI(UsdPhysics.FilteredPairsAPI):
                continue
            destination = s.GetPrimAtPath(old.GetPath())
            if not destination:
                continue
            targets = [Sdf.Path(remap(t, localmap)) for t in old.GetRelationship('physics:filteredPairs').GetTargets()]
            assert all(s.GetPrimAtPath(t.GetPrimPath()) for t in targets), (old.GetPath(), targets)
            UsdPhysics.FilteredPairsAPI.Apply(destination).CreateFilteredPairsRel().SetTargets(targets)
            restored_filters += 1
        home_names = list(robot.GetAttribute('routeManager:homeJointNames').Get())
        robot.GetAttribute('routeManager:homeJointPositions').Set([home[n] for n in home_names])
        attr(robot, 'routeManager:jointCoordinateConvention', Sdf.ValueTypeNames.String,
             'official RM65 URDF joint_1..joint_6, no angle signs or zero offsets; arm link_6 is flange')
        ctrl = s.GetPrimAtPath(rootpath + '/ROS2/Graph/DriveController')
        if ctrl:
            cfg = json.loads(ctrl.GetAttribute('inputs:configJson').Get())
            cfg['transport_arm_home'] = {n: home[n] for n in cfg['transport_arm_home']}
            ctrl.GetAttribute('inputs:configJson').Set(json.dumps(cfg, ensure_ascii=False))
            robot.GetAttribute('routeManager:mobileConfig').Set(json.dumps(cfg, ensure_ascii=False))
        # 腕相机已换成法兰父坐标，静态TF必须与Camera实际变换同时更新。
        for side in ['right', 'left']:
            cp = next(p for p in s.Traverse() if p.IsA(UsdGeom.Camera) and p.GetName() == side + '_wrist_d435_rgb_camera')
            ep = next(p for p in s.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName() == side + '_arm_6_link')
            xc = UsdGeom.XformCache()
            t = np.asarray(xc.GetLocalToWorldTransform(cp) * xc.GetLocalToWorldTransform(ep).GetInverse()).T @ np.diag([1, -1, -1, 1])
            tf = s.GetPrimAtPath(rootpath + '/ROS2/Graph/OpticalTF_' + side + '_hand_camera')
            tf.GetAttribute('inputs:translation').Set(Gf.Vec3d(*t[:3, 3]))
            q = Rotation.from_matrix(t[:3, :3]).as_quat()
            tf.GetAttribute('inputs:rotation').Set(Gf.Quatd(q[3], Gf.Vec3d(*q[:3])))
        if filename == 'humanoid_robot.usd':
            base = next(p for p in s.Traverse() if p.GetName() == 'base_link' and p.HasAPI(UsdPhysics.RigidBodyAPI))
            lp = s.DefinePrim(str(base.GetPath()) + '/Lidars', 'Xform')
            lp.GetReferences().AddReference('components/lidar_mounts.usd')
        # 原生静态TF通过USD节点保存，不依赖另外起robot_state_publisher。
        template = s.GetPrimAtPath(rootpath + '/ROS2/Graph/OpticalTF_right_hand_camera')
        edges = [(side + '_arm_6_link', side + '_' + frame + '_frame', np.eye(4))
                 for side in ['right', 'left'] for frame in ['flange', 'calibration_tcp']]
        if filename == 'humanoid_robot.usd':
            edges += [('base_link', r['name'], np.array(r['matrix_base_from_mount'])) for r in report['lidars']]
        for parent, child, t in edges:
            dst = rootpath + '/ROS2/Graph/FixedTF_' + child
            assert Sdf.CopySpec(s.GetRootLayer(), template.GetPath(), s.GetRootLayer(), dst)
            p = s.GetPrimAtPath(dst)
            p.SetDisplayName('FixedTF_' + child)
            p.GetAttribute('inputs:parentFrameId').Set(parent)
            p.GetAttribute('inputs:childFrameId').Set(child)
            p.GetAttribute('inputs:translation').Set(Gf.Vec3d(*t[:3, 3]))
            q = Rotation.from_matrix(t[:3, :3]).as_quat()
            p.GetAttribute('inputs:rotation').Set(Gf.Quatd(q[3], Gf.Vec3d(*q[:3])))
        # 全局机器人语义的关系在组合后的入口作者化，而不是写入独立组件。
        from usd.schema.isaac.robot_schema.utils import PopulateRobotSchemaFromArticulation
        PopulateRobotSchemaFromArticulation(s, robot)
        for p in s.TraverseAll():
            if p.GetDisplayName() and not p.GetDisplayName().isascii():
                p.SetDisplayName(p.GetName())
        s.GetRootLayer().Save()
        report[filename] = {'robot_path': rootpath, 'sha256': sha(out / filename),
                             'assembly_collision_filter_bodies_restored': restored_filters,
                             'camera_count': sum(p.IsA(UsdGeom.Camera) for p in s.Traverse()),
                             'rigid_bodies': sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in s.Traverse()),
                             'native_mimic_constraints': sum('PhysxMimicJointAPI:' in a for p in s.Traverse() for a in p.GetAppliedSchemas()),
                             'relative_component_references': True}
        print('ASSEMBLED', filename, report[filename], flush=True)

    shutil.copy2(args.source / 'run.sh', out / 'run.sh')
    (out / 'run.sh').chmod(0o755)
    report['status'] = 'built'
    report['lidar_measurement_frame_inferred'] = False
    report['point_cloud_enabled'] = False
    report['chassis_mass_includes_original_fixed_sensors_not_added_twice'] = True
    (work / 'assembly_build.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print('ASSEMBLY_BUILD_COMPLETE', flush=True)


if __name__ == '__main__':
    main()
