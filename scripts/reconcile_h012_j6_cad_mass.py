"""将H012的J6聚合刚体改用11-16 CAD整体物性，避免再次叠加官方link_6。"""
import argparse
import csv
import hashlib
import json
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path


MASS_FIELDS = {'physics:mass', 'physics:centerOfMass', 'physics:diagonalInertia',
               'physics:principalAxes'}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ['source', 'output', 'cad', 'assembly']:
        parser.add_argument('--'+key, type=Path, required=True)
    args = parser.parse_args()
    assert args.source.resolve() != args.output.resolve() and not args.output.exists()
    shutil.copytree(args.source, args.output)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'hide_ui': True, 'width': 1280, 'height': 720,
        'disable_viewport_updates': True, 'extra_args': ['--/app/renderer/enabled=false']})
    try:
        build(args)
    finally:
        app.close()


def build(args):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from pxr import Usd, UsdGeom, UsdPhysics, Sdf, Gf
    source = ET.parse(args.cad).getroot()
    assembly = json.loads(args.assembly.read_text())
    csv_path = args.cad.with_suffix('.csv')
    with csv_path.open(encoding='utf-8-sig') as stream:
        cad_rows = {r['Link Name']: r for r in csv.DictReader(stream)}
    expected = {}
    for side, letter in [('right', 'Y'), ('left', 'Z')]:
        link = source.find("link[@name='%s6']" % letter)
        inertial = link.find('inertial')
        origin = inertial.find('origin')
        mass = float(inertial.find('mass').get('value'))
        values = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        tensor = np.array([[values['ixx'], values['ixy'], values['ixz']],
                           [values['ixy'], values['iyy'], values['iyz']],
                           [values['ixz'], values['iyz'], values['izz']]])
        rotation = Rotation.from_euler('xyz', list(map(float, origin.get('rpy').split()))).as_matrix()
        # 这是同一刚体换坐标，不是两刚体合并；关于质心的惯量只旋转，不额外平移。
        transform = np.linalg.inv(np.asarray(assembly['mounts'][side]['former_CAD_arm6_from_flange']))
        com = transform[:3, :3] @ np.array(list(map(float, origin.get('xyz').split()))) + transform[:3, 3]
        tensor = transform[:3, :3] @ rotation @ tensor @ rotation.T @ transform[:3, :3].T
        eig = np.linalg.eigvalsh(tensor)
        assert mass > 0 and eig.min() > 0 and 2*eig.max() <= eig.sum()+1e-12
        row = cad_rows[letter+'6']
        assert abs(float(row['Mass'])-mass) < 1e-12
        expected[side+'_arm_6_link'] = {'cad_link': letter+'6', 'cad_joint': letter+'6-JOINT',
            'mass_kg': mass, 'com_m': com.tolist(), 'inertia_com_kg_m2': tensor.tolist(),
            'usd_from_cad_frame': transform.tolist(), 'sw_components': row['SW Components'].split(';'),
            'source_policy': 'CAD_whole_terminal_link_no_official_j6_addition'}

    def snapshot(stage):
        rows = {}
        def digest(value):
            # 大型Vt网格数组按原始值哈希，避免把数百万顶点转成长字符串占满内存。
            if type(value).__module__ == 'pxr.Vt':
                array = np.asarray(value)
                if array.dtype.kind != 'O':
                    return hashlib.sha256(str((array.dtype, array.shape)).encode()+array.tobytes()).hexdigest()
            return hashlib.sha256(str(value).encode()).hexdigest()
        for prim in stage.TraverseAll():
            rows[str(prim.GetPath())+'#type'] = str((prim.GetTypeName(), prim.GetAppliedSchemas(),
                prim.IsActive(), prim.IsInstanceable(), prim.GetMetadata('displayName')))
            for attribute in prim.GetAttributes():
                if prim.GetName() in expected and (attribute.GetName() in MASS_FIELDS or
                        attribute.GetName().startswith('assembly:mass')):
                    continue
                if attribute.HasAuthoredValueOpinion():
                    rows[str(attribute.GetPath())] = str((digest(attribute.Get()),
                        [(t, digest(attribute.Get(t))) for t in attribute.GetTimeSamples()]))
            for relationship in prim.GetRelationships():
                rows[str(relationship.GetPath())] = str(relationship.GetTargets())
        return rows

    reports = {}
    for name in ['humanoid_robot.usd', 'rm65_right_arm_gripper.usd']:
        path = args.output/name
        stage = Usd.Stage.Open(str(path.resolve()))
        before = snapshot(stage)
        bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        total_before = sum(float(UsdPhysics.MassAPI(p).GetMassAttr().Get()) for p in bodies)
        updated = []
        for prim in bodies:
            if prim.GetName() not in expected:
                continue
            entry = expected[prim.GetName()]
            side = prim.GetName().split('_')[0]
            joint = next(p for p in stage.Traverse() if p.GetName() == side+'_arm_6_joint')
            assert UsdPhysics.Joint(joint).GetBody1Rel().GetTargets() == [prim.GetPath()]
            api = UsdPhysics.MassAPI(prim)
            previous = float(api.GetMassAttr().Get())
            assert abs(previous-entry['mass_kg']-.14434) < 2e-6, '仅替换已审计的官方J6加CAD聚合值'
            eig, axes = np.linalg.eigh(np.array(entry['inertia_com_kg_m2']))
            if np.linalg.det(axes) < 0:
                axes[:, 0] *= -1
            quat = Rotation.from_matrix(axes).as_quat()
            api.CreateMassAttr(entry['mass_kg'])
            api.CreateCenterOfMassAttr(Gf.Vec3f(*entry['com_m']))
            api.CreateDiagonalInertiaAttr(Gf.Vec3f(*eig))
            api.CreatePrincipalAxesAttr(Gf.Quatf(quat[3], Gf.Vec3f(*quat[:3])))
            prim.CreateAttribute('assembly:massSource', Sdf.ValueTypeNames.String, custom=True).Set(
                '11-16 CAD Y6/Z6 whole terminal rigid body replaces stock link_6 aggregate; '
                'no additional official link_6 mass; gripper counted independently; CAD declarations, not weighing')
            prim.CreateAttribute('assembly:massSourceUrdfSha256', Sdf.ValueTypeNames.String, custom=True).Set(sha(args.cad))
            entry = dict(entry, prim_path=str(prim.GetPath()), joint_path=str(joint.GetPath()),
                previous_mass_kg=previous, removed_addition_kg=previous-entry['mass_kg'])
            updated.append(entry)
        assert len(updated) == (2 if name == 'humanoid_robot.usd' else 1)
        assert before == snapshot(stage), '质量以外的机构、几何、相机、碰撞或Graph被改变'
        stage.GetRootLayer().Save()
        reopened = Usd.Stage.Open(str(path.resolve()))
        assert snapshot(reopened) == before
        reports[name] = {'source_sha256': sha(args.source/name), 'sha256': sha(path),
            'updated_bodies': updated, 'total_before_kg': total_before,
            'total_after_kg': sum(float(UsdPhysics.MassAPI(p).GetMassAttr().Get()) for p in reopened.Traverse()
                if p.HasAPI(UsdPhysics.RigidBodyAPI)),
            'non_j6_properties_signature': hashlib.sha256(json.dumps(before, sort_keys=True).encode()).hexdigest(),
            'non_j6_properties_unchanged': True}
        print('J6_MASS_UPDATED', name, reports[name]['total_after_kg'], flush=True)
    # 裸臂组件仍保存厂商原参数；总装覆盖的是同一个prim，不是另添一个有质量的刚体。
    for path in (args.source/'components').rglob('*'):
        if path.is_file():
            assert sha(path) == sha(args.output/path.relative_to(args.source))
    report = {'status': 'built_pending_runtime_validation', 'date': '2026-11-18',
        'cad_urdf_sha256': sha(args.cad), 'cad_csv_sha256': sha(csv_path),
        'assembly_frame_source_sha256': sha(args.assembly), 'models': reports,
        'evidence_boundary': 'URDF/CSV define Y6/Z6 as whole child links of joint6; stock link_6 '
            'visual is replaced by the CAD wrist assembly. FB internal BOM/material properties '
            'are not supplied: this establishes model aggregate ownership, not a part-by-part hardware mass audit.',
        'physical_weighing': False}
    (args.output/'docs/j6_mass_reconciliation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
    table = args.output/'docs/mass_properties.csv'
    with table.open(encoding='utf-8-sig') as stream:
        reader = csv.DictReader(stream)
        fields, rows = reader.fieldnames, list(reader)
    for row in rows:
        if row['link'] not in expected:
            continue
        e = expected[row['link']]
        row.update(source_policy=e['source_policy'], cad_links=e['cad_link'], official_links='',
            mass_kg=e['mass_kg'], frame_method='same whole CAD body; COM transformed, inertia about COM rotated; no aggregation')
        row.update(zip(['com_x_m', 'com_y_m', 'com_z_m'], e['com_m']))
        I = e['inertia_com_kg_m2']
        row.update(ixx_kg_m2=I[0][0], iyy_kg_m2=I[1][1], izz_kg_m2=I[2][2],
            ixy_kg_m2=I[0][1], ixz_kg_m2=I[0][2], iyz_kg_m2=I[1][2])
    with table.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
