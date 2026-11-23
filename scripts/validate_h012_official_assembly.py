"""分别用URDF独立FK、USD关节框架和6.2原生物理反馈验收组合装配。"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import sysconfig
import traceback
import xml.etree.ElementTree as ET


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('file', type=Path)
    p.add_argument('--official', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--runtime', action='store_true')
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'hide_ui': True, 'width': 1280, 'height': 720,
                         'disable_viewport_updates': True,
                         'extra_args': ['--enable', 'isaacsim.ros2.bridge', '--enable', 'omni.graph.scriptnode',
                                        '--/app/omni.graph.scriptnode/enable_opt_in=false',
                                        '--/app/renderer/enabled=false',
                                        '--/exts/isaacsim.core.simulation_manager/default_engine=physx',
                                        '--/exts/isaacsim.physics.newton/auto_switch_on_startup=false']})
    try:
        verify(args, app)
    except Exception:
        (args.output / 'failure.txt').write_text(traceback.format_exc())
        raise
    finally:
        import omni.timeline
        omni.timeline.get_timeline_interface().stop()
        for _ in range(3):
            app.update()
        app.close()


def verify(args, app):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema
    import omni.usd
    import omni.timeline

    def xyzquat(pos, q):
        t = np.eye(4)
        t[:3, :3] = Rotation.from_quat(list(q.GetImaginary()) + [float(q.GetReal())]).as_matrix()
        t[:3, 3] = pos
        return t

    def error(a, b):
        return [float(np.linalg.norm(a[:3, 3] - b[:3, 3])),
                float(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude())]

    source = ET.parse(args.official).getroot()
    chain = []
    for i in range(1, 7):
        j = source.find(f"joint[@name='joint_{i}']")
        o = j.find('origin')
        t = np.eye(4)
        t[:3, :3] = Rotation.from_euler('xyz', list(map(float, o.get('rpy').split()))).as_matrix()
        t[:3, 3] = list(map(float, o.get('xyz').split()))
        chain.append((t, np.array(list(map(float, j.find('axis').get('xyz').split()))), j.find('limit')))

    def official_fk(q):
        t = np.eye(4)
        axes = []
        for (o, axis, _), value in zip(chain, q):
            t = t @ o
            axes.append(t[:3, :3] @ axis)
            move = np.eye(4)
            move[:3, :3] = Rotation.from_rotvec(axis * value).as_matrix()
            t = t @ move
        return t, axes

    if args.runtime:
        from isaacsim.core.simulation_manager import SimulationManager
        SimulationManager.switch_physics_engine('physx')
        omni.usd.get_context().open_stage(str(args.file.resolve()))
        stage = omni.usd.get_context().get_stage()
    else:
        stage = Usd.Stage.Open(str(args.file.resolve()))
    root = next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
    bodies = {p.GetName(): p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
    home = dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(), root.GetAttribute('routeManager:homeJointPositions').Get()))
    cameras = [p for p in Usd.PrimRange(root) if p.IsA(UsdGeom.Camera)]
    assert len(cameras) == (7 if 'dual' not in args.file.name else 2)
    assert sum(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in stage.Traverse()) == 1
    assert sum(s.startswith('PhysxMimicJointAPI:') for p in stage.Traverse() for s in p.GetAppliedSchemas()) == 22
    missing = []
    for p in stage.TraverseAll():
        assert not p.GetDisplayName() or p.GetDisplayName().isascii(), str(p.GetPath())
        for r in p.GetRelationships():
            for t in r.GetTargets():
                if not stage.GetPrimAtPath(t.GetPrimPath()):
                    missing.append((str(r.GetPath()), str(t)))
    assert not missing, missing[:20]
    result = {'status': 'checking', 'model': args.file.name,
              'sha256': hashlib.sha256(args.file.read_bytes()).hexdigest(), 'cameras': len(cameras),
              'rigid_bodies': len(bodies), 'native_mimic': 22, 'unresolved_relationships': missing,
              'fk': {}, 'runtime': None}
    rng = np.random.default_rng(17112026)
    for side in ['right', 'left']:
        samples = [np.zeros(6), np.array([home[f'{side}_arm_{i}_joint'] for i in range(1, 7)])]
        samples += list(rng.uniform([-2.8, -2., -2., -2.8, -2., -5.8], [2.8, 2., 2., 2.8, 2., 5.8], (200, 6)))
        rows = []
        for q in samples:
            actual = np.eye(4)
            for i, value in enumerate(q, 1):
                jp = joints[f'{side}_arm_{i}_joint']
                j = UsdPhysics.Joint(jp)
                a = xyzquat(j.GetLocalPos0Attr().Get(), j.GetLocalRot0Attr().Get())
                b = xyzquat(j.GetLocalPos1Attr().Get(), j.GetLocalRot1Attr().Get())
                move = np.eye(4)
                axis = np.eye(3)['XYZ'.index(UsdPhysics.RevoluteJoint(jp).GetAxisAttr().Get())]
                move[:3, :3] = Rotation.from_rotvec(axis * value).as_matrix()
                actual = actual @ a @ move @ np.linalg.inv(b)
                limit = chain[i - 1][2]
                assert abs(float(jp.GetAttribute('drive:angular:physics:maxForce').Get()) - float(limit.get('effort'))) < 1e-6
                assert abs(float(jp.GetAttribute('physics:lowerLimit').Get()) - np.degrees(float(limit.get('lower')))) < 1e-4
            wanted, _ = official_fk(q)
            rows.append(error(actual, wanted))
        largest = np.max(rows, axis=0)
        assert largest[0] < 2e-6 and largest[1] < 2e-6, (side, largest)
        result['fk'][side] = {'samples': len(samples), 'max_translation_m': float(largest[0]),
                               'max_rotation_rad': float(largest[1]), 'angle_signs': [1]*6, 'angle_zero_offsets_rad': [0]*6}
        # 法兰到相机光学原点与保存手眼X一致；没有额外带入旧67mm腕壳偏移。
        camera = next(p for p in cameras if p.GetName() == side + '_wrist_d435_rgb_camera')
        cache = UsdGeom.XformCache()
        relative = np.asarray(cache.GetLocalToWorldTransform(camera) *
                              cache.GetLocalToWorldTransform(bodies[side + '_arm_6_link']).GetInverse()).T
        optical = relative @ np.diag([1, -1, -1, 1])
        if side == 'right':
            x = np.asarray(camera.GetAttribute('routeManager:calibrationTcpToCameraOptical').Get()).T
            assert np.allclose(optical, x, atol=2e-12), (optical, x,
                [(str(p.GetPath()), str(p.GetAttribute('xformOpOrder').Get()),
                  np.asarray(UsdGeom.Xformable(p).GetLocalTransformation()).T.tolist())
                 for p in [camera, camera.GetParent(), camera.GetParent().GetParent(), bodies[side + '_arm_6_link']]
                 if p.IsA(UsdGeom.Xformable)])
            result['right_handeye_preserved_in_flange_frame'] = True
        result['fk'][side]['flange_from_camera_optical'] = optical.tolist()
    if not args.runtime:
        result['status'] = 'passed'
        (args.output / 'validation.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
        print('MODULAR_STATIC_PASSED', result['model'], result['fk'], flush=True)
        return

    from isaacsim.core.prims import Articulation
    sys.path.insert(0, str(Path(sysconfig.get_paths()['purelib']) / 'isaacsim/exts/isaacsim.ros2.core/humble/rclpy'))
    import rclpy
    from sensor_msgs.msg import JointState, CameraInfo
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node('official_assembly_verification')
    latest = {}
    transforms = {}
    dynamic_transforms = {}
    subs = []
    pubs = {side: node.create_publisher(JointState, f'/rm65_robot/sim/{side}_arm/control/joint_states', 10) for side in ['right', 'left']}
    for side in ['right', 'left']:
        def receive(msg, key=side):
            latest[key] = dict(zip(msg.name, msg.position))
        subs.append(node.create_subscription(JointState, f'/rm65_robot/sim/{side}_arm/feedback/joint_states', receive, 10))
    def receive_info(msg):
        latest['right_camera_k'] = list(msg.k)
    subs.append(node.create_subscription(CameraInfo, '/rm65_robot/sim/right_wrist_d435_rgb_camera/color/camera_info', receive_info, 10))
    from rclpy.qos import QoSProfile, DurabilityPolicy
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def receive_tf(msg):
        for t in msg.transforms:
            transforms[t.child_frame_id] = {'parent': t.header.frame_id,
                'xyz': [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z],
                'xyzw': [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]}
    subs.append(node.create_subscription(TFMessage, '/tf_static', receive_tf, qos))
    def receive_dynamic_tf(msg):
        for t in msg.transforms:
            dynamic_transforms[t.child_frame_id] = t.header.frame_id
    subs.append(node.create_subscription(TFMessage, '/tf', receive_dynamic_tf, 100))
    timeline = omni.timeline.get_timeline_interface()
    def update(n):
        for _ in range(n):
            app.update()
            for _ in range(12):
                rclpy.spin_once(node, timeout_sec=0.)
    timeline.play()
    update(100)
    assert SimulationManager.get_active_physics_engine() == 'physx', SimulationManager.get_active_physics_engine()
    artroot = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    art = Articulation(str(artroot.GetPath()), name='official_assembly', reset_xform_properties=False)
    art.initialize()
    names = list(art.dof_names)
    bi = {n: i for i, n in enumerate(art.body_names)}
    def positions():
        return dict(zip(names, np.asarray(art.get_joint_positions()).reshape(-1).tolist()))
    def all_poses():
        x = np.asarray(art._physics_view.get_link_transforms())[0]
        poses = {}
        for n, i in bi.items():
            t = np.eye(4)
            t[:3, :3] = Rotation.from_quat(x[i, 3:]).as_matrix()
            t[:3, 3] = x[i, :3]
            poses[n] = t
        return poses
    initial = positions()
    initial_errors = {n: abs(initial[n] - home[n]) for n in names if '_arm_' in n}
    assert max(initial_errors.values()) < .02, initial_errors
    assert initial['right_arm_6_joint'] < 0
    records = []
    def measure(label):
        q = positions()
        assert all(np.isfinite(list(q.values())))
        poses = all_poses()
        for side in ['right', 'left']:
            values = np.array([q[f'{side}_arm_{i}_joint'] for i in range(1, 7)])
            measured = np.linalg.inv(poses[side + '_arm_base_link']) @ poses[side + '_arm_6_link']
            predicted, _ = official_fk(values)
            e = error(measured, predicted)
            assert e[0] < .0005 and e[1] < .002, (label, side, e)
            assert side in latest, ('no_feedback', side)
            feedback_error = max(abs(latest[side][f'{side}_arm_{i}_joint'] - values[i - 1]) for i in range(1, 7))
            assert feedback_error < .003
            records.append({'label': label, 'side': side, 'q_feedback_rad': values.tolist(),
                             'flange_error_translation_m': e[0], 'flange_error_rotation_rad': e[1],
                             'ROS_feedback_error_rad': feedback_error})
        return q, poses
    measure('open_and_play_without_initial_joint_write')
    direction_rows = []
    for side in ['right', 'left']:
        for axis in [4, 6]:
            q0, p0 = measure(f'{side}_J{axis}_before_positive_motion')
            qv = [q0[f'{side}_arm_{i}_joint'] for i in range(1, 7)]
            direction = official_fk(qv)[1][axis - 1]
            before = np.linalg.inv(p0[side + '_arm_base_link']) @ p0[f'{side}_arm_{axis}_link']
            msg = JointState()
            msg.name = [f'{side}_arm_{axis}_joint']
            msg.position = [home[msg.name[0]] + .06]
            pubs[side].publish(msg)
            update(130)
            q1, p1 = measure(f'{side}_J{axis}_plus_0.06rad')
            after = np.linalg.inv(p1[side + '_arm_base_link']) @ p1[f'{side}_arm_{axis}_link']
            rv = Rotation.from_matrix(after[:3, :3] @ before[:3, :3].T).as_rotvec()
            dot = float(np.dot(rv, direction))
            cosine = dot / float(np.linalg.norm(rv))
            assert dot > .04 and cosine > .995
            assert abs(q1[msg.name[0]] - msg.position[0]) < .01
            direction_rows.append({'joint': msg.name[0], 'physical_projection_on_official_axis_rad': dot,
                                    'direction_cosine': cosine, 'actual_rad': q1[msg.name[0]]})
            msg.position = [home[msg.name[0]]]
            pubs[side].publish(msg)
            update(90)
    # 多轴组合同时下发，验证链式定义而不只验证独立转腕。
    for k, delta in enumerate([[.07, -.04, .06, -.08, .05, -.12],
                                [-.05, .05, -.03, .09, -.04, .1],
                                [.03, .02, -.05, -.04, .03, -.07], [0]*6]):
        for side in ['right', 'left']:
            msg = JointState()
            msg.name = [f'{side}_arm_{i}_joint' for i in range(1, 7)]
            msg.position = [home[n] + d for n, d in zip(msg.name, delta)]
            pubs[side].publish(msg)
        update(170)
        q, _ = measure(f'combined_pose_{k}')
        assert max(abs(q[f'{side}_arm_{i}_joint'] - home[f'{side}_arm_{i}_joint'] - delta[i - 1])
                   for side in ['right', 'left'] for i in range(1, 7)) < .012
    if 'dual' not in args.file.name:
        expected = json.loads((args.file.parent.parent / 'work/assembly_build.json').read_text())['lidars']
        for row in expected:
            got = transforms.get(row['name'])
            assert got and got['parent'] == 'base_link', (row['name'], got)
            assert np.max(np.abs(np.array(got['xyz']) - np.array(row['matrix_base_from_mount'])[:3, 3])) < 1e-10
    for side in ['right', 'left']:
        for f in ['flange', 'calibration_tcp']:
            assert transforms[side + '_' + f + '_frame']['parent'] == side + '_arm_6_link'
    assert not set(transforms).intersection(dynamic_transforms), sorted(set(transforms).intersection(dynamic_transforms))
    parents = {child: t['parent'] for child, t in transforms.items()}
    parents.update(dynamic_transforms)
    # 固定双臂还发布固定世界帧到torso_link的边；整机由odom作为唯一根。
    assert len(parents) == (80 if 'dual' not in args.file.name else 53), len(parents)
    roots = set(parents.values()) - set(parents)
    assert len(roots) == 1, roots
    if 'dual' not in args.file.name:
        assert roots == {'odom'}, roots
    for child in parents:
        seen = set()
        while child in parents:
            assert child not in seen, child
            seen.add(child)
            child = parents[child]
        assert child in roots, child
    assert abs(latest['right_camera_k'][0] - 607.5989782638869) < .0001
    result['runtime'] = {'initial_arm_max_error_rad': max(initial_errors.values()),
                           'physics_engine': SimulationManager.get_active_physics_engine(),
                           'tensor_view_class': str(type(art._physics_view)),
                           'initial_right_j6_rad': initial['right_arm_6_joint'], 'dof_count': len(names),
                           'positive_motion_checks': direction_rows, 'multi_pose_flange_checks': records,
                           'static_TF': transforms, 'right_camera_K': latest['right_camera_k'],
                           'TF_parent_tree': parents,
                           'initial_positions_written': False, 'software_sign_mapping': False,
                           'real_robot_commands_sent': False}
    result['status'] = 'passed'
    (args.output / 'validation.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    print('MODULAR_RUNTIME_PASSED', result['model'], len(records), direction_rows, flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
