"""只读PhysX刚体关节框架，避免扩展依赖项目抓取/机器人运行时。"""
import math


def read_joint(stage, joint, interface, cache):
    from pxr import Gf

    def quaternion(value):
        q = Gf.Quatd(value)
        if not math.isfinite(q.GetLength()) or q.GetLength() < 1e-9:
            raise RuntimeError('阀门刚体四元数无效')
        return q.GetNormalized()

    def body(path):
        raw = interface.get_rigidbody_transformation(str(path))
        if not raw or not raw.get('ret_val', False):
            raise RuntimeError('阀门物理反馈不可用：' + str(path))
        p = Gf.Vec3d(*raw['position'])
        x, y, z, w = raw['rotation']
        if not all(math.isfinite(v) for v in p):
            raise RuntimeError('阀门位置反馈无效')
        q = quaternion(Gf.Quatd(w, Gf.Vec3d(x, y, z)))
        matrix = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
        scale = Gf.Vec3d(*[math.sqrt(sum(matrix[i][j] ** 2 for j in range(3))) for i in range(3)])
        return p, q, scale

    paths0 = joint.GetRelationship('physics:body0').GetTargets()
    paths1 = joint.GetRelationship('physics:body1').GetTargets()
    if len(paths0) != 1 or len(paths1) != 1:
        raise RuntimeError('阀门关节刚体关系无效')
    axis = joint.GetAttribute('physics:axis').Get()
    if axis not in ('X', 'Y', 'Z'):
        raise RuntimeError('阀门旋转轴无效')
    p0, q0, s0 = body(paths0[0])
    p1, q1, s1 = body(paths1[0])
    r0 = quaternion(Gf.Quatd(joint.GetAttribute('physics:localRot0').Get()))
    r1 = quaternion(Gf.Quatd(joint.GetAttribute('physics:localRot1').Get()))
    relative = (q0 * r0).GetInverse() * (q1 * r1)
    along = relative.GetImaginary()['XYZ'.index(axis)]
    angle = math.degrees(2. * math.atan2(along, relative.GetReal()))
    angle = (angle + 180.) % 360. - 180.
    anchor0 = p0 + Gf.Rotation(q0).TransformDir(Gf.CompMult(s0, Gf.Vec3d(joint.GetAttribute('physics:localPos0').Get())))
    anchor1 = p1 + Gf.Rotation(q1).TransformDir(Gf.CompMult(s1, Gf.Vec3d(joint.GetAttribute('physics:localPos1').Get())))
    return {'angle_deg_wrapped': angle, 'anchor_gap_mm': (anchor1 - anchor0).GetLength() * 1000.}, None, s1
