"""独立读取CAD与PhysX，验证J6整体物性、ROS关节控制和原生夹爪闭环。"""
import argparse
import hashlib
import json
import math
import time
import traceback
import xml.etree.ElementTree as ET
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ['package', 'cad', 'official', 'output']:
        parser.add_argument('--'+key, type=Path, required=True)
    parser.add_argument('--model', choices=['full', 'right'], help='在独立 Kit 进程中只验收指定机型')
    parser.add_argument('--physics-only', action='store_true', help='通过 PhysX 位置目标验证运动和物性')
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    from isaacsim import SimulationApp
    extra_args = ['--/app/renderer/enabled=false', '--enable', 'isaacsim.ros2.bridge', '--enable', 'omni.graph.scriptnode',
        '--/app/omni.graph.scriptnode/enable_opt_in=false',
        '--/exts/isaacsim.core.simulation_manager/default_engine=physx',
        '--/exts/isaacsim.physics.newton/auto_switch_on_startup=false']
    app = SimulationApp({'headless': True, 'hide_ui': True, 'width': 1280, 'height': 720,
        'disable_viewport_updates': True, 'extra_args': extra_args})
    try:
        validate(args, app)
    except Exception:
        args.output.with_suffix('.failure.txt').write_text(traceback.format_exc())
        raise
    finally:
        import omni.timeline
        omni.timeline.get_timeline_interface().stop()
        for _ in range(5):
            app.update()
        app.close()


def validate(args, app):
    import numpy as np
    import omni.usd
    import omni.timeline
    import rclpy
    from sensor_msgs.msg import JointState
    from rclpy.qos import qos_profile_sensor_data
    from scipy.spatial.transform import Rotation
    from scipy.optimize import brentq
    from pxr import Usd, UsdPhysics, UsdGeom, UsdUtils, Sdf
    from isaacsim.core.simulation_manager import SimulationManager
    SimulationManager.switch_physics_engine('physx')
    cad, official = ET.parse(args.cad).getroot(), ET.parse(args.official).getroot()
    timeline = omni.timeline.get_timeline_interface()
    reports = {}

    def inertial(link):
        el = link.find('inertial')
        origin = el.find('origin')
        c = np.array(list(map(float, origin.get('xyz').split())))
        R = Rotation.from_euler('xyz', list(map(float, origin.get('rpy').split()))).as_matrix()
        v = {k: float(x) for k, x in el.find('inertia').attrib.items()}
        I = np.array([[v['ixx'], v['ixy'], v['ixz']], [v['ixy'], v['iyy'], v['iyz']],
                      [v['ixz'], v['iyz'], v['izz']]])
        return float(el.find('mass').get('value')), c, R @ I @ R.T

    def pump(frames, node=None):
        for _ in range(frames):
            app.update()
            if node:
                rclpy.spin_once(node, timeout_sec=0.)

    for model_name, filename, dofs in [('full', 'humanoid_robot.usd', 49),
                                       ('right', 'rm65_right_arm_gripper.usd', 18)]:
        if args.model and model_name != args.model:
            continue
        path = args.package/filename
        original = hashlib.sha256(path.read_bytes()).hexdigest()
        omni.usd.get_context().open_stage(str(path.resolve()))
        pump(5)
        stage = omni.usd.get_context().get_stage()
        stage.SetEditTarget(stage.GetSessionLayer())
        root = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
        robot = next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
        bodies = {p.GetName(): p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
        authored_total = sum(float(UsdPhysics.MassAPI(p).GetMassAttr().Get()) for p in bodies.values())
        timeline.play()
        pump(120)

        def bind():
            return SimulationManager.get_physics_sim_view().create_articulation_view(str(root.GetPath()))

        view = bind()
        names, links = list(view.shared_metatype.dof_names), list(view.shared_metatype.link_names)
        assert len(names) == dofs and len(links) == len(bodies)
        masses = np.asarray(view.get_masses())[0]
        coms = np.asarray(view.get_coms())[0, :, :3]
        tensors = np.asarray(view.get_inertias())[0].reshape(-1, 3, 3)
        actual_total = float(np.asarray(masses, dtype=float).sum())
        assert abs(actual_total-authored_total) < 2e-5
        rows = []
        for i, name in enumerate(links):
            api = UsdPhysics.MassAPI(bodies[name])
            quat = api.GetPrincipalAxesAttr().Get()
            R = Rotation.from_quat(list(quat.GetImaginary())+[quat.GetReal()]).as_matrix()
            I = R @ np.diag(api.GetDiagonalInertiaAttr().Get()) @ R.T
            assert abs(masses[i]-api.GetMassAttr().Get()) < 3e-6
            assert np.max(abs(coms[i]-np.asarray(api.GetCenterOfMassAttr().Get()))) < 2e-7
            assert np.max(abs(tensors[i]-I)) < 5e-7
            expected = None
            if name in ['left_arm_6_link', 'right_arm_6_link']:
                side = name.split('_')[0]
                m, c, I = inertial(cad.find("link[@name='%s6']" % ('Y' if side == 'right' else 'Z')))
                # 独立显式轴变换验证：右侧(x,z,-y-67mm)，左侧(x,-z,y-67mm)。
                R = np.array([[1., 0., 0.], [0., 0., 1. if side == 'right' else -1.],
                              [0., -1. if side == 'right' else 1., 0.]])
                c = R @ c + [0, 0, -.067]
                I = R @ I @ R.T
                expected = (m, c, I)
            elif name.startswith(('left_arm_', 'right_arm_')):
                suffix = name.split('_arm_')[1]
                if suffix == 'base_link' or suffix in [str(j)+'_link' for j in range(1, 6)]:
                    expected = inertial(official.find("link[@name='%s']" %
                        ('base_link' if suffix == 'base_link' else 'link_'+suffix.split('_')[0])))
            if expected:
                em, ec, ei = expected
                assert abs(masses[i]-em) < 3e-6 and np.max(abs(coms[i]-ec)) < 2e-7
                assert np.max(abs(tensors[i]-ei)) < 5e-7, (name, tensors[i], ei)
            rows.append({'link': name, 'mass_kg': float(masses[i]), 'com_m': coms[i].tolist(),
                         'inertia_com_kg_m2': tensors[i].tolist(), 'independent_source_checked': expected is not None})
        assert not any('camera' in name and name != 'chest_camera_link' for name in links)

        def command(values):
            targets = np.asarray(view.get_dof_position_targets()).copy()
            for name, value in values.items():
                targets[0, names.index(name)] = value
            view.set_dof_position_targets(targets, np.array([0], dtype=np.int32))

        node = None
        ros_result = None
        physics_result = None
        if args.physics_only:
            joint_name = 'right_arm_6_joint'
            index = names.index(joint_name)
            initial = float(np.asarray(view.get_dof_positions())[0, index])
            target = initial + .08
            command({joint_name: target})
            pump(120)
            actual = float(np.asarray(view.get_dof_positions())[0, index])
            assert abs(actual-target) < .005, (actual, target)
            physics_result = {'target_rad': target, 'actual_rad': actual}
            command({joint_name: initial})
            pump(120)
        else:
            if not rclpy.ok():
                rclpy.init()
            node = rclpy.create_node('h012_j6_mass_validation_'+str(dofs))
            messages = []
            subscriber = node.create_subscription(JointState, '/rm65_robot/sim/right_arm/feedback/joint_states',
                lambda msg: messages.append(msg), qos_profile_sensor_data)
            pub = node.create_publisher(JointState, '/rm65_robot/sim/right_arm/control/joint_states', 1)
            deadline = time.monotonic() + 10.
            while time.monotonic() < deadline and (pub.get_subscription_count() < 1 or not messages):
                pump(1, node)
                time.sleep(.005)  # DDS发现按墙钟推进，停用渲染时固定帧数可能不足。
            assert pub.get_subscription_count() >= 1 and messages, (
                pub.get_subscription_count(), node.count_publishers('/rm65_robot/sim/right_arm/feedback/joint_states'))
            joint_name = 'right_arm_6_joint'
            initial = float(np.asarray(view.get_dof_positions())[0, names.index(joint_name)])
            target = initial+.08
            messages.clear()
            for _ in range(120):
                msg = JointState(name=[joint_name], position=[target])
                pub.publish(msg)
                pump(1, node)
            actual = float(np.asarray(view.get_dof_positions())[0, names.index(joint_name)])
            deadline = time.monotonic() + 5.
            feedback = None
            while time.monotonic() < deadline:
                for msg in reversed(messages):
                    if joint_name in msg.name and abs(msg.position[msg.name.index(joint_name)]-target) < .005:
                        feedback = msg.position[msg.name.index(joint_name)]
                        break
                if feedback is not None:
                    break
                pump(1, node)
                time.sleep(.005)
            assert feedback is not None and abs(actual-target) < .005, (actual, target, len(messages))
            ros_result = {'target_rad': target, 'actual_rad': actual, 'feedback_rad': feedback,
                          'feedback_messages': len(messages)}
            pub.publish(JointState(name=[joint_name], position=[initial]))
            pump(120, node)

        loops = [UsdPhysics.Joint(p) for p in stage.Traverse() if 'closure_joint' in p.GetName()]
        model = json.loads(robot.GetAttribute('routeManager:gripperStrokeModelJson').Get())
        opening = lambda q: model['c_m']+model['a_m']*math.cos(q)+model['b_m']*math.sin(q)
        leaders = [name for name in names if name in ['left_gripper_joint', 'right_gripper_joint']]
        samples = []
        for width in [.02, .12, .08638]:
            goal = model['q_max_rad'] if width == .12 else brentq(lambda q: opening(q)-width, 0, model['q_max_rad'])
            command({name: goal for name in leaders})
            pump(120, node)
            q, poses = np.asarray(view.get_dof_positions())[0], np.asarray(view.get_link_transforms())[0]
            assert np.isfinite(q).all() and np.isfinite(poses).all()
            measured = [opening(float(q[names.index(name)])) for name in leaders]
            assert max(abs(w-width) for w in measured) < .0003
            errors = []
            for joint in loops:
                anchors = []
                for rel, attr in [(joint.GetBody0Rel(), joint.GetLocalPos0Attr()),
                                  (joint.GetBody1Rel(), joint.GetLocalPos1Attr())]:
                    pose = poses[links.index(rel.GetTargets()[0].name)]
                    anchors.append(pose[:3]+Rotation.from_quat(pose[3:]).apply(np.asarray(attr.Get())))
                errors.append(float(np.linalg.norm(anchors[0]-anchors[1])))
            assert max(errors) < .0001
            samples.append({'request_m': width, 'actual_opening_m': measured, 'max_closure_error_m': max(errors)})
        lift = []
        if dofs == 49:
            initial_torso = float(np.asarray(view.get_dof_positions())[0, names.index('torso_pitch_joint')])
            for value in [-.1, -.48, 0.]:
                command({'lift_joint': value})
                pump(180, node)
                q = np.asarray(view.get_dof_positions())[0]
                assert abs(q[names.index('lift_joint')]-value) < .003
                assert abs(q[names.index('torso_pitch_joint')]-initial_torso) < .003
                lift.append({'requested_m': value, 'actual_m': float(q[names.index('lift_joint')])})
        if node is not None:
            node.destroy_node()
        timeline.stop()
        pump(8)
        timeline.play()
        pump(120)
        view = bind()
        assert np.isfinite(view.get_dof_positions()).all()
        assert abs(float(np.asarray(view.get_masses(), dtype=float).sum())-actual_total) < 2e-5
        timeline.stop()
        pump(8)
        layers, assets, missing = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(path.resolve())))
        assert not assets and not missing
        assert hashlib.sha256(path.read_bytes()).hexdigest() == original
        reports[filename] = {'status': 'passed', 'sha256': original, 'dofs': dofs, 'body_count': len(links),
            'runtime_total_kg': actual_total, 'runtime_mass_properties': rows, 'ros_j6_control': ros_result,
            'tensor_j6_control': physics_result,
            'native_gripper': samples, 'lift': lift, 'stop_play_checked': True,
            'robot_camera_count': sum(p.IsA(UsdGeom.Camera) for p in Usd.PrimRange(robot)),
            'missing_dependencies': 0, 'source_unchanged': True}
        print('J6_NATIVE_VALIDATED', filename, actual_total, flush=True)
    args.output.write_text(json.dumps({'status': 'passed', 'runtime': 'Isaac Sim 6.2 CPU PhysX 240Hz',
        'models': reports, 'independent_inertial_check': 'CAD whole Y6/Z6 transformed without official J6 addition; official base/J1-J5 retained'},
        ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
