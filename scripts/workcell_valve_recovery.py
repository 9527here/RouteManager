"""已验几何的松爪、轴向退出恢复；不转阀门、不重置轮轴。"""
def recover(executor,root,output):
    import json,numpy as np
    from pathlib import Path
    from valve_runtime import _Runtime,_policy,_passive,_contact_pairs,_tool_backing_clearances,_grip_map
    from valve_plan import ValvePlanner
    from valve_feedback import capture
    from valve_safety import ValveSafety
    repo=Path(__file__).resolve().parents[1];out=Path(output);out.mkdir(parents=True,exist_ok=False)
    contract=json.loads((repo/'outputs/valve_operation_20261102/jitter/isolated_solver/bench_control_contract.json').read_text())
    # 上次保护的零速停车指令先按正常step收敛，禁止直接清除竞争状态。
    base=getattr(executor,'_base_cmd',None)
    if base is not None:assert all(abs(float(base[k]))<1e-12 for k in ('vx','vy','wz'))
    executor.world.play()
    try:
     for _ in range(240):
      if getattr(executor,'_base_cmd',None) is None:break
      executor.step()
     assert getattr(executor,'_base_cmd',None) is None,'零速停车尚未完成'
    finally:executor.world.pause()
    executor.world.play();runtime=None
    try:
     s=capture(executor,root);policy=_policy(None);_passive(s,policy)
     planner=ValvePlanner(contract['urdf_live']);planner.independent_anchor(s)
     safety=ValveSafety(executor,directory=out/'geometry')
     kwargs={k:policy[k]for k in ('environment_margin_m','self_margin_m','contact_penetration_m')}
     kwargs['contact_pairs']=_contact_pairs(safety,s['wheel_joint']['body1']);kwargs['clearance_overrides']=_tool_backing_clearances(safety,s['wheel_joint']['body1'],policy)
     actual=safety.check_configuration(refresh=True,**kwargs);assert actual['safe'],'恢复起点碰撞检查失败'
     opened=safety.full_q(_grip_map(planner,safety,1000.));opening=safety.check_path([safety.q.copy(),opened],**kwargs)
     (out/'preflight.json').write_text(json.dumps({'actual':actual,'opening':opening},indent=2));assert opening['safe']
     internal={'snapshot':s,'planner':planner,'safety':safety,'plan':{'angle_deg':0.},'collision_kwargs':kwargs,'feedback_cache':True}
     runtime=_Runtime(executor,root,out,internal,policy)
     runtime.grip(False)
     s=runtime._read_snapshot();runtime._guard(s);anchor=planner.independent_anchor(s);axis=np.asarray(s['geometry']['axis_world'])
     retreat=planner.plan_line(anchor['q'],anchor['tcp'],anchor['tcp']+.12*axis,anchor['R_flange'],anchor['tcp_off'],anchor['R_ab'],anchor['t_ab'],name='recovery_retreat')
     (out/'retreat.json').write_text(json.dumps(retreat,indent=2));runtime.stream(retreat['waypoints'],'recovery_retreat')
     final=runtime._read_snapshot();runtime._guard(final)
     assert not final['contacts']['left_pad_touching']and not final['contacts']['right_pad_touching']
     (out/'result.json').write_text(json.dumps({'success':True,'operation':'release_and_retreat_only','wheel_angle':final['wheel_angle_deg_wrapped'],'metrics':runtime.metrics},indent=2))
    finally:
     if runtime:runtime.close_feedback()
     executor.world.pause()
