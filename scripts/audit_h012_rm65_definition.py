"""独立读取原结构/官方URDF和真机JSON，复核轴正向、机械零位及肩座登记。"""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def transform(element):
    m = np.eye(4)
    if element is not None:
        m[:3, :3] = Rotation.from_euler('xyz', list(map(float, element.get('rpy', '0 0 0').split()))).as_matrix()
        m[:3, 3] = list(map(float, element.get('xyz', '0 0 0').split()))
    return m


def fk(chain, q):
    t = np.eye(4)
    axes = []
    for j, angle in zip(chain, q):
        t = t @ transform(j.find('origin'))
        axis = np.array(list(map(float, j.find('axis').get('xyz').split())))
        axes.append((t[:3, :3] @ axis, t[:3, 3].copy()))
        motion = np.eye(4)
        motion[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
        t = t @ motion
    return t, axes


def error(a, b):
    return [float(np.linalg.norm(a[:3, 3] - b[:3, 3]) * 1000),
            float(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude() * 180 / np.pi)]


def vertices(path):
    with Path(path).open('rb') as f:
        f.read(80)
        n = int.from_bytes(f.read(4), 'little')
        v = np.fromfile(f, dtype=[('n', '<f4', (3,)), ('v', '<f4', (3, 3)), ('a', '<u2')], count=n)
    return v['v'].reshape(-1, 3).astype(float)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--official', required=True, type=Path)
    p.add_argument('--structure', required=True, type=Path)
    p.add_argument('--calibration', required=True, type=Path)
    p.add_argument('--assembly-report', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    args = p.parse_args()
    a = json.loads(args.assembly_report.read_text())
    off = ET.parse(args.official).getroot()
    cad = ET.parse(args.structure / 'urdf/URDF.urdf').getroot()
    calibration = json.loads(args.calibration.read_text())
    official_chain = [off.find(f"joint[@name='joint_{i}']") for i in range(1, 7)]
    qvalues = [np.zeros(6)] + [np.array(s['joints'][:6]) for s in calibration['samples']]
    qvalues += list(np.random.default_rng(20261117).uniform(-1.2, 1.2, (80, 6)))
    result = {'status': 'checking', 'official_urdf_sha256': hashlib.sha256(args.official.read_bytes()).hexdigest(),
              'calibration_sha256': hashlib.sha256(args.calibration.read_bytes()).hexdigest(), 'arms': {}}
    for side, letter in [('right', 'Y'), ('left', 'Z')]:
        chain = [next(j for j in cad.findall('joint') if j.find('child').get('link') == f'{letter}{i}') for i in range(1, 7)]
        base = np.array(a['mounts'][side]['CAD_base_from_official_base'])
        flange = np.array(a['mounts'][side]['former_CAD_arm6_from_flange'])
        scores = []
        for signs in itertools.product([-1, 1], repeat=6):
            es = [error(fk(chain, q * signs)[0] @ flange, base @ fk(official_chain, q)[0]) for q in qvalues[:21]]
            rms = np.sqrt(np.mean(np.square(es), axis=0))
            scores.append((float(rms[0] + rms[1]), list(signs), rms.tolist()))
        scores.sort()
        assert scores[0][1] == [1, 1, 1, -1, 1, -1], scores[:2]
        mapped = [error(fk(chain, q * scores[0][1])[0] @ flange, base @ fk(official_chain, q)[0]) for q in qvalues]
        c0, ca = fk(chain, np.zeros(6))
        o0, oa = fk(official_chain, np.zeros(6))
        axis_rows = []
        for i, ((cv, cp), (ov, op)) in enumerate(zip(ca, oa), 1):
            ov = base[:3, :3] @ ov
            op = base[:3, :3] @ op + base[:3, 3]
            axis_rows.append({'joint': i, 'CAD_dot_official_at_zero': float(np.dot(cv, ov)),
                              'parallel_line_separation_mm': float(np.linalg.norm(np.cross(cp - op, ov))*1000)})
        official_mesh = vertices(args.official.parent.parent / 'meshes/base_link.STL')
        expected = (base @ np.column_stack([official_mesh, np.ones(len(official_mesh))]).T).T[:, :3]
        cad_mesh = vertices(args.structure / 'meshes' / (letter + 'B.STL'))
        distances = cKDTree(cad_mesh).query(expected)[0]
        bounds_error = float(np.max(np.abs(np.array([expected.min(0), expected.max(0)]) -
                                                  np.array([cad_mesh.min(0), cad_mesh.max(0)]))))
        assert bounds_error < .00003
        assert max(e[0] for e in mapped) < 2. and max(e[1] for e in mapped) < .12
        result['arms'][side] = {'samples': len(qvalues), 'signs_CAD_from_official': scores[0][1],
                                'best_mapping_RMS_mm_deg': scores[0][2], 'runner_up': scores[1],
                                'joint_angle_zero_offsets_rad': [0] * 6,
                                'zero_flange_residual_mm_deg': error(c0 @ flange, base @ o0),
                                'mapped_CAD_official_max_mm_deg': np.max(mapped, axis=0).tolist(),
                                'axes_at_zero': axis_rows,
                                'base_mesh_bound_max_difference_mm': bounds_error * 1000,
                                'base_surface_vertex_median_difference_mm': float(np.median(distances)*1000),
                                'torso_from_official_base': a['mounts'][side]['torso_from_official_base'],
                                'direct_hardware_samples': 20 if side == 'right' else 0}
    reported_base = np.eye(4)
    reported_base[:3, :3] = Rotation.from_euler('x', -np.pi/2).as_matrix()
    samples = []
    for row in calibration['samples']:
        t = np.eye(4)
        t[:3, :3] = Rotation.from_euler('xyz', row['tcp_pose'][3:]).as_matrix()
        t[:3, 3] = row['tcp_pose'][:3]
        samples.append(error(reported_base @ fk(official_chain, row['joints'][:6])[0], t))
    assert np.max(samples, axis=0)[0] < .55 and np.max(samples, axis=0)[1] < .12
    result['controller_samples'] = {'count': len(samples), 'position_rotation_max_mm_deg': np.max(samples, axis=0).tolist(),
                                     'position_rotation_RMS_mm_deg': np.sqrt(np.mean(np.square(samples), axis=0)).tolist(),
                                     'official_urdf_d6_m': .18448, 'manufacturer_MDH_d6_m': .184,
                                     'difference_not_fitted_away': True, 'reported_base_from_official': reported_base.tolist(),
                                     'calibration_tcp_is_flange_not_fingertip': True,
                                     'scope': 'recorded joint/TCP consistency, not new measured hardware accuracy'}
    result['status'] = 'passed'
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2))
    print('RM65_DEFINITION_AUDIT_PASSED', json.dumps(result['controller_samples'], ensure_ascii=False))


if __name__ == '__main__':
    main()
