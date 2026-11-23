"""用原生 Physics Inspector 复验 H012 的运动、接触和实际关节状态。"""

import argparse
import gc
import hashlib
import json
import math
from pathlib import Path
import time
import traceback

from fix_h012_self_collision import arm_side, rigid_owner


def verify(args, app):
    import carb
    import numpy as np
    import omni.kit.app
    import omni.physx
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.physxsupportui.bindings import _physxSupportUi as support
    from omni.physxsupportui.scripts.extension import PhysxSupportUiExtension
    from pxr import PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdPhysics
    from scipy.spatial.transform import Rotation

    source_hash = hashlib.sha256(args.file.read_bytes()).hexdigest()
    context = omni.usd.get_context()
    assert context.open_stage(str(args.file.resolve()))
    for _ in range(12):
        app.update()
    stage = context.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    root = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    robot = next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
    graph = stage.GetPrimAtPath(robot.GetPath().AppendChild('ROS2'))
    if graph:
        graph.SetActive(False)

    bodies = {str(p.GetPath()): p.GetName() for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
    pad_points = {}
    cache = UsdGeom.XformCache()
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(prim).ComputeVisibility() == 'invisible':
            continue
        owner = rigid_owner(prim)
        if owner and owner.GetName().endswith('_pad_link'):
            local = cache.GetLocalToWorldTransform(prim) * cache.GetLocalToWorldTransform(owner).GetInverse()
            matrix = np.asarray(local).T
            vertices = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get())
            pad_points.setdefault(owner.GetName(), []).append(vertices @ matrix[:3,:3].T + matrix[:3,3])
    pad_points = {name: np.concatenate(sets) for name,sets in pad_points.items()}
    for path, name in bodies.items():
        if arm_side(name):
            contact_api = PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(path))
            contact_api.CreateThresholdAttr(0.)

    carb.settings.get_settings().set_bool(support.SETTINGS_PHYSICS_INSPECTOR_ENABLED, True)
    for _ in range(12):
        app.update()
    extension = next(obj for obj in gc.get_objects() if type(obj) is PhysxSupportUiExtension)
    window = next(w for w in extension._inspector._inspector_windows if w._model_inspector is not None)
    window._inspector_panel.set_use_omni_ui(True)
    model = window._model_inspector
    model.set_selected_paths([str(root.GetPath())])
    model.get_control_type_model().set_value(int(support.PhysXInspectorModelControlType.JOINT_DRIVE))

    timeline = omni.timeline.get_timeline_interface()
    phase_start = None
    contacts = {}
    records = []
    results = []

    def contact_events(headers, data):
        if phase_start is None:
            return
        phase_time = timeline.get_current_time() - phase_start
        for header in headers:
            paths = (str(PhysicsSchemaTools.intToSdfPath(header.actor0)),
                     str(PhysicsSchemaTools.intToSdfPath(header.actor1)))
            if not all(path in bodies for path in paths) or header.num_contact_data == 0:
                continue
            names = tuple(sorted(bodies[path] for path in paths))
            if not any(arm_side(name) for name in names):
                continue
            gap = min(float(data[index].separation) for index in
                      range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data))
            row = contacts.setdefault(names, {'body_pair': list(names), 'frames': 0,
                'min_separation_m': math.inf, 'settled_min_separation_m': None})
            row['frames'] += 1
            if gap < row['min_separation_m']:
                row['min_separation_m'] = gap
                row['peak_at_s'] = phase_time
                row['shapes'] = [str(PhysicsSchemaTools.intToSdfPath(actor)) for actor in
                                 (header.collider0, header.collider1)]
            if phase_time >= contact_settle_time:
                previous = row['settled_min_separation_m']
                row['settled_min_separation_m'] = gap if previous is None else min(gap, previous)

    subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(contact_events)
    contact_settle_time = 0.

    def wait(seconds, observe):
        start = timeline.get_current_time()
        deadline = time.monotonic() + 45
        while timeline.get_current_time() < start + seconds:
            assert time.monotonic() < deadline, '物理时间未按预期推进'
            app.update()
            observe()

    def apply_sliders(values):
        entries = []
        for name, value in values.items():
            path = str(joints[name].GetPath())
            items = model.get_items_matching_paths([path])
            assert len(items) == 1, name
            native_model = model.get_item_value_model(items[0], 3)
            entries.append((path, value, native_model))

        called = []
        def update(_):
            for path, value, native_model in entries:
                native_model.set_value(value)
                # 无窗口时滚动区域可能没接上委托事件，仍调用原生滑块的同一个回调。
                window._inspector_panel._delegate_tree._on_value_changed(native_model, path)
            called.append(True)

        app_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(update)
        app.update()
        app_subscription.unsubscribe()
        assert called == [True]

    SimulationManager.switch_physics_engine('physx')
    timeline.play()
    wait(.25, lambda: None)
    view = SimulationManager.get_physics_sim_view().create_articulation_view(str(root.GetPath()))
    names = list(view.shared_metatype.dof_names)
    right_names = [f'right_arm_{axis}_joint' for axis in range(1,7)]
    left_names = [f'left_arm_{axis}_joint' for axis in range(1,7)]
    assert len(names) in (49,18) and all(n in names for n in right_names)

    def measure():
        joints_actual = np.asarray(view.get_dof_positions())[0].copy()
        links = np.asarray(view.get_link_transforms())[0]
        assert np.isfinite(joints_actual).all() and np.isfinite(links).all()
        assert np.allclose(np.linalg.norm(links[:, 3:], axis=1), 1., atol=.001)
        return joints_actual

    def opening(poses, side):
        reference = poses[f'{side}_gripper_link']
        to_local = Rotation.from_quat(reference[3:]).inv()
        edges = []
        for finger in ('right','left'):
            name = f'{side}_gripper_{finger}_pad_link'
            link_pose = poses[name]
            world_pts = Rotation.from_quat(link_pose[3:]).apply(pad_points[name]) + link_pose[:3]
            edges.append(to_local.apply(world_pts-reference[:3])[:,0])
        return float(edges[0].min() - edges[1].max())

    def one_motion(label, values, seconds=2., ramp=0.):
        nonlocal phase_start, contacts, contact_settle_time
        contacts = {}
        phase_start = timeline.get_current_time()
        contact_settle_time = seconds+ramp-.35
        initial = measure()
        if values and not ramp:
            apply_sliders(values)
        peak = 0.
        def observe():
            nonlocal peak
            current = measure()
            peak = max(peak,float(np.max(abs(current-initial))))
        if ramp:
            starting_values = {name: initial[names.index(name)] for name in values}
            starting_values = {name: val if name == 'lift_joint' else math.degrees(val)
                               for name, val in starting_values.items()}
            increments = 20
            for step in range(1, increments+1):
                fraction = step/increments
                apply_sliders({name: starting_values[name] + fraction*(goal-starting_values[name])
                               for name,goal in values.items()})
                wait(ramp/increments, observe)
        wait(seconds, observe)
        actual = measure()
        phase_start = None
        contact_rows = sorted(contacts.values(), key=lambda row: row['min_separation_m'])
        native_poses = dict(zip(view.shared_metatype.link_names, np.asarray(view.get_link_transforms())[0]))
        sides = ['right','left'] if 'lift_joint' in names else ['right']
        phase = {
            'name': label, 'slider_values': values,
            'actual': {name: float(actual[i] if name == 'lift_joint' else math.degrees(actual[i]))
                       for i,name in enumerate(names) if 'arm_' in name or name in values},
            'contacts': contact_rows, 'maximum_state_change': peak,
            'finger_gap_m': {side: opening(native_poses, side) for side in sides},
        }
        record = {'joints': {'name': names, 'position': actual.tolist()},
                  'pose_world': {name: pose.tolist() for name,pose in native_poses.items()}}
        records.append((label,record))
        results.append(phase)
        print('SELF_COLLISION_TEST', label, json.dumps({
            'actual': phase['actual'],
            'contacts': [(r['body_pair'], round(1000*r['min_separation_m'],4)) for r in contact_rows[:9]],
        }, ensure_ascii=False), flush=True)

    captures = json.loads(args.pose.read_text())['joints']
    goal = dict(zip(captures['name'], captures['position']))
    physical_target = {name: math.degrees(goal[name]) for name in right_names}
    one_motion('home', {}, 1.8)
    raw_home = dict(zip(names,np.asarray(view.get_dof_position_targets())[0]))
    whole_robot = 'lift_joint' in names
    if whole_robot:
        one_motion('lift_for_snapshot', {'lift_joint': goal['lift_joint']})
    one_motion('user_right_folded', physical_target, 3.2)

    home_angles = {n: math.degrees(raw_home[n]) for n in right_names}
    one_motion('right_return', home_angles, 2.8)
    if whole_robot and not args.short:
        mirror = {left: -physical_target[right] for left,right in zip(left_names,right_names)}
        one_motion('mirrored_left_folded', mirror, 3.2)
        one_motion('left_return', {n:math.degrees(raw_home[n]) for n in left_names}, 2.8)
        one_motion('lift_return', {'lift_joint': 0.}, 2.5)
        one_motion('right_toward_torso', {'right_arm_3_joint': -100.}, 2.4)
        one_motion('torso_return', {'right_arm_3_joint': home_angles['right_arm_3_joint']}, 2.4)
    if args.extra:
        for motion in json.loads(args.extra.read_text()):
            one_motion(motion['name'], motion['sliders'], motion.get('seconds', 2.6), motion.get('ramp', 0.))

    mass = float(np.asarray(view.get_masses(), dtype=float).sum())
    timeline.stop()
    for _ in range(10):
        app.update()
    subscription = None
    assert source_hash == hashlib.sha256(args.file.read_bytes()).hexdigest()
    args.output.mkdir(parents=True, exist_ok=True)
    for name, row in records:
        (args.output / (name+'.json')).write_text(json.dumps(row, ensure_ascii=False, indent=2))
    report = {'source_sha256': source_hash, 'native_sliders': True, 'dofs': len(names), 'mass_kg': mass,
              'model': args.file.name, 'motions': results}
    (args.output / 'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print('SELF_COLLISION_TEST_FINISHED', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--file', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--pose', required=True, type=Path)
    parser.add_argument('--extra', type=Path)
    parser.add_argument('--short', action='store_true')
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args()
    from isaacsim import SimulationApp

    extra_args = ['--enable', 'omni.physx.supportui', '--/crashreporter/url=']
    if not args.gui:
        extra_args.append('--/app/renderer/enabled=false')
    app = SimulationApp({'headless': not args.gui, 'hide_ui': not args.gui,
                         'disable_viewport_updates': not args.gui, 'extra_args': extra_args})
    try:
        verify(args, app)
    except Exception:
        args.output.mkdir(parents=True, exist_ok=True)
        (args.output / 'error.txt').write_text(traceback.format_exc())
        raise
    finally:
        app.close()


if __name__ == '__main__':
    main()
