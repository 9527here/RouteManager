"""以原生Inspector绑定的滑块模型验收停止态、提交/放弃与播放驱动切换。"""
import argparse
import hashlib
import json
import time
import traceback
from pathlib import Path

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--file', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
p.add_argument('--gui', action='store_true')
p.add_argument('--arm-body', action='store_true')
p.add_argument('--arm-pose', type=Path)
p.add_argument('--solver-iterations', type=int, nargs=2)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=True)
source_sha = hashlib.sha256(a.file.read_bytes()).hexdigest()
from isaacsim import SimulationApp
app = SimulationApp({'headless': not a.gui, 'hide_ui': not a.gui, 'width': 1500, 'height': 950,
    'extra_args': ['--enable', 'omni.physx.supportui', '--enable', 'isaacsim.ros2.bridge',
        '--enable', 'omni.graph.scriptnode', '--/app/omni.graph.scriptnode/enable_opt_in=false',
        '--/exts/isaacsim.physics.newton/auto_switch_on_startup=false',
        '--/exts/isaacsim.core.simulation_manager/default_engine=physx']})
try:
    import numpy as np
    import carb
    import omni.usd
    import omni.ui as ui
    import omni.timeline
    import omni.physxsupportui
    from pxr import Usd, UsdPhysics, UsdGeom
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.physxsupportui.bindings import _physxSupportUi as b
    SimulationManager.switch_physics_engine('physx')
    settings = carb.settings.get_settings()
    settings.set_bool(b.SETTINGS_PHYSICS_INSPECTOR_ENABLED, False)
    def pump(count=10):
        for _ in range(count):
            app.update()
            time.sleep(.005)
    pump(3)
    omni.usd.get_context().open_stage(str(a.file.resolve()))
    pump()
    stage = omni.usd.get_context().get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    authored_mass = sum(float(UsdPhysics.MassAPI(p).GetMassAttr().Get()) for p in stage.Traverse()
        if p.HasAPI(UsdPhysics.RigidBodyAPI))
    root = next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    if a.solver_iterations:
        from pxr import PhysxSchema
        api = PhysxSchema.PhysxArticulationAPI.Apply(root)
        api.CreateSolverPositionIterationCountAttr(a.solver_iterations[0])
        api.CreateSolverVelocityIterationCountAttr(a.solver_iterations[1])
    joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
    arm_contacts = []
    contact_phase = [None]
    collision_group_shape_count = None
    if a.arm_body:
        import omni.physx
        from pxr import PhysxSchema, PhysicsSchemaTools
        robot_prim = next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'))
        memberships = [UsdPhysics.CollisionGroup(p).GetCollidersCollectionAPI().ComputeMembershipQuery()
            for p in Usd.PrimRange(robot_prim) if p.IsA(UsdPhysics.CollisionGroup)]
        active_shapes = [p for p in Usd.PrimRange(robot_prim) if p.HasAPI(UsdPhysics.CollisionAPI)
            and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() != False]
        assert all(sum(q.IsPathIncluded(p.GetPath()) for q in memberships) == 1 for p in active_shapes)
        collision_group_shape_count = len(active_shapes)
        for p in stage.Traverse():
            if p.GetName() in ['torso_link', 'base_link'] and p.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.)
        def on_contacts(headers, data):
            if contact_phase[0] is None:
                return
            for h in headers:
                actors = [str(PhysicsSchemaTools.intToSdfPath(v)).rsplit('/', 1)[-1] for v in [h.actor0, h.actor1]]
                if any(n in ['torso_link', 'base_link'] for n in actors) and any('_arm_' in n or '_gripper' in n for n in actors) and h.num_contact_data:
                    arm_contacts.append({'phase': contact_phase[0], 'actors': actors,
                        'minimum_separation_m': min(float(c.separation) for c in data[h.contact_data_offset:h.contact_data_offset+h.num_contact_data])})
        contact_subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contacts)
    lift = joints['lift_joint']
    carriage = stage.GetPrimAtPath(UsdPhysics.Joint(lift).GetBody1Rel().GetTargets()[0])
    settings.set_bool(b.SETTINGS_PHYSICS_INSPECTOR_ENABLED, True)
    pump()
    window = next(w for w in ui.Workspace.get_windows() if w.title.startswith('Physics Inspector:'))
    window._inspector_panel.set_use_omni_ui(True)
    model = window._model_inspector
    model.set_selected_paths([str(root.GetPath())])
    model.get_control_type_model().set_value(int(b.PhysXInspectorModelControlType.JOINT_STATE))
    pump()
    rows = []
    def pose(prim):
        return np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(prim))
    initial = pose(carriage)
    initial_torso = joints['torso_pitch_joint'].GetAttribute('state:angular:physics:position').Get()
    def ui_call(fn):
        calls = []
        def invoke(_):
            fn()
            calls.append(True)
        subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(invoke)
        app.update()
        subscription.unsubscribe()
        assert calls == [True]
        pump(12)
    def slider(name, value):
        prim = joints[name]
        items = model.get_items_matching_paths([str(prim.GetPath())])
        assert len(items) == 1, (name, items)
        native_value = model.get_item_value_model(items[0], 3)
        attribute = model.get_joint_value_attribute_name(str(prim.GetPath()))
        def change():
            native_value.set_value(value)
            # 无窗口布局可能尚未为滚动行挂接事件；调用原生面板该滑块的同一个回调。
            window._inspector_panel._delegate_tree._on_value_changed(native_value, str(prim.GetPath()))
            window._inspector._inspector_simulation.start_authoring_simulation(attribute)
        ui_call(change)
    for value in [-.1, -.24, -.48, 0.]:
        slider('lift_joint', value)
        actual = float(lift.GetAttribute('state:linear:physics:position').Get())
        current = pose(carriage)
        delta = current[3, :3]-initial[3, :3]
        torso = float(joints['torso_pitch_joint'].GetAttribute('state:angular:physics:position').Get())
        row = {'phase': 'Inspector位置滑块', 'requested_m': value, 'actual_m': actual,
            'carriage_delta_xyz_m': delta.tolist(), 'carriage_rotation_error': float(np.max(abs(current[:3, :3]-initial[:3, :3]))),
            'torso_delta_deg': torso-initial_torso}
        rows.append(row)
        print('INSPECTOR_UI', json.dumps(row, ensure_ascii=False), flush=True)
        assert abs(actual-value) < .0001
        assert np.linalg.norm(delta-[0, 0, -value]) < .0002
        assert row['carriage_rotation_error'] < .0001 and abs(row['torso_delta_deg']) < .001
    ui_call(window._on_commit_authoring_state)
    slider('lift_joint', -.1)
    ui_call(window._on_reset_to_authoring_start)
    assert np.linalg.norm(pose(carriage)[3, :3]-initial[3, :3]) < .0002
    timeline = omni.timeline.get_timeline_interface()
    # 时间线操作在更新循环外，覆盖已发生过退出的Inspector→正常播放切换。
    timeline.play()
    pump(120)
    view = SimulationManager.get_physics_sim_view().create_articulation_view(str(root.GetPath()))
    names = list(view.shared_metatype.dof_names)
    index = names.index('lift_joint')
    assert len(names) == 49 and np.isfinite(view.get_dof_positions()).all()
    model.get_control_type_model().set_value(int(b.PhysXInspectorModelControlType.JOINT_DRIVE))
    pump()
    for value in [-.1, -.2, 0.]:
        slider('lift_joint', value)
        start = timeline.get_current_time()
        while timeline.get_current_time()-start < 2.:
            app.update()
        q = np.asarray(view.get_dof_positions())[0]
        row = {'phase': 'Play中Inspector驱动滑块', 'requested_m': value, 'actual_m': float(q[index]),
            'torso_actual_rad': float(q[names.index('torso_pitch_joint')])}
        rows.append(row)
        print('INSPECTOR_PLAY', json.dumps(row, ensure_ascii=False), flush=True)
        assert np.isfinite(q).all() and abs(q[index]-value) < .003
        assert abs(row['torso_actual_rad']) < .005
    arm_checks = []
    if a.arm_body:
        for side, goal in [('left', 90.), ('right', -100.)]:
            joint_name = side+'_arm_3_joint'
            contact_phase[0] = side
            slider(joint_name, goal)
            start = timeline.get_current_time()
            while timeline.get_current_time()-start < 3.:
                app.update()
            q = np.asarray(view.get_dof_positions())[0]
            actual = float(np.degrees(q[names.index(joint_name)]))
            contacts = [r for r in arm_contacts if r['phase'] == side]
            assert contacts and abs(actual-goal) > 10., (side, actual, len(contacts))
            separation = min(r['minimum_separation_m'] for r in contacts)
            assert separation > -.002, (side, separation)
            slider(joint_name, 0.)
            start = timeline.get_current_time()
            while timeline.get_current_time()-start < 2.:
                app.update()
            restored = float(np.degrees(np.asarray(view.get_dof_positions())[0, names.index(joint_name)]))
            assert abs(restored) < .6, (side, restored)
            check = {'side': side, 'commanded_deg': goal, 'actual_blocked_deg': actual,
                'contacts': len(contacts), 'worst_separation_m': separation, 'returned_deg': restored}
            arm_checks.append(check)
            print('INSPECTOR_ARM_CONTACT', json.dumps(check, ensure_ascii=False), flush=True)
        contact_phase[0] = None
    mass = float(np.asarray(view.get_masses(), dtype=float).sum())
    assert abs(mass-authored_mass) < .00002
    timeline.stop()
    pump(20)
    model.get_control_type_model().set_value(int(b.PhysXInspectorModelControlType.JOINT_STATE))
    pump()
    slider('lift_joint', -.1)
    assert abs(lift.GetAttribute('state:linear:physics:position').Get()+.1) < .0001
    ui_call(window._on_reset_to_authoring_start)
    timeline.play()
    pump(60)
    assert np.isfinite(SimulationManager.get_physics_sim_view().create_articulation_view(str(root.GetPath())).get_dof_positions()).all()
    if a.arm_body and a.arm_pose:
        view = SimulationManager.get_physics_sim_view().create_articulation_view(str(root.GetPath()))
        model.get_control_type_model().set_value(int(b.PhysXInspectorModelControlType.JOINT_DRIVE))
        pump()
        slider('lift_joint', 0.)
        start = timeline.get_current_time()
        while timeline.get_current_time()-start < 2.:
            app.update()
        if a.arm_pose:
            snapshot = json.loads(a.arm_pose.read_text())
            requested = {n: float(np.degrees(snapshot['targets'][i])) for i, n in enumerate(snapshot['dof_names']) if n.startswith('right_arm_')}
            home = {n: float(np.degrees(np.asarray(view.get_dof_position_targets())[0, names.index(n)])) for n in requested}
            contact_phase[0] = 'right_user_pose'
            for n, value in requested.items():
                slider(n, value)
            start = timeline.get_current_time()
            while timeline.get_current_time()-start < 3.:
                app.update()
            actual = {n: float(np.degrees(np.asarray(view.get_dof_positions())[0, names.index(n)])) for n in requested}
            contacts = [r for r in arm_contacts if r['phase'] == 'right_user_pose']
            pillar = [r for r in contacts if 'base_link' in r['actors'] and any(n.startswith('right_') for n in r['actors'])]
            assert pillar and max(abs(actual[n]-requested[n]) for n in actual) > 2., (actual, len(pillar))
            worst = min(r['minimum_separation_m'] for r in contacts)
            (a.output/'user_pose_contacts.json').write_text(json.dumps({'actual_deg':actual,'requested_deg':requested,'contacts':contacts},ensure_ascii=False,indent=2))
            assert worst > -.002, worst
            check = {'phase': '用户截图姿态', 'requested_deg': requested, 'actual_blocked_deg': actual,
                'pillar_contacts': len(pillar), 'worst_separation_m': worst,
                'scope': '阻止进入已证实相交的姿态；未假定任意关节直返路径都无碰撞'}
            arm_checks.append(check)
            print('INSPECTOR_USER_POSE', json.dumps(check, ensure_ascii=False), flush=True)
        contact_phase[0] = None
    timeline.stop()
    pump(10)
    report = {'status': 'passed', 'source_sha256': source_sha, 'gui_rendering': a.gui, 'samples': rows,
        'raw_dofs': 49, 'runtime_mass_kg': mass, 'native_slider_models_from_app_update': True,
        'commit_discard_and_two_play_stop_cycles': True, 'source_unchanged': hashlib.sha256(a.file.read_bytes()).hexdigest() == source_sha}
    report['arm_body_contact_checks'] = arm_checks
    report['solver_iteration_override'] = a.solver_iterations
    report['single_group_per_active_robot_collider'] = collision_group_shape_count
    assert report['source_unchanged']
    (a.output/'inspector_validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print('INSPECTOR_VALIDATED', flush=True)
except Exception:
    (a.output/'failure.txt').write_text(traceback.format_exc())
    raise
finally:
    import omni.timeline
    omni.timeline.get_timeline_interface().stop()
    pump(5)
    app.close()
