"""复用三阀已验空载工位切换；不是机器人导航。"""

def _dynamic_body_indices(paths, kinematic_paths):
    """只向动力学刚体写速度，PhysX 不允许设置运动学固定件的速度。"""
    import numpy as np
    return np.array([i for i, path in enumerate(paths) if str(path) not in kinematic_paths], np.uint32)


def switch_station(executor,index,output):
    import json,numpy as np
    from pathlib import Path
    import omni.usd
    from pxr import Usd,UsdGeom,Gf
    from scipy.spatial.transform import Rotation
    from isaacsim.core.simulation_manager import SimulationManager
    from valve_feedback import capture
    from valve_safety import ValveSafety
    from valve_runtime import _competing_controllers
    roots=['/World/ValveStation','/World/ValveStation2','/World/ValveStation3']
    stage=omni.usd.get_context().get_stage();out=Path(output);out.mkdir(parents=True,exist_ok=False)
    def dump(path,obj):path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False))
    def empty(s):
     c=s['contacts'];assert c['available'] and c['contact_count']==0 and not c['left_pad_touching'] and not c['right_pad_touching'],'空载接触检查失败'
    def whole(g,poses):
     return g.check_configuration(q=g.q.copy(),poses=poses,environment_margin_m=.012,self_margin_m=.008)
    def fixture_pairs(g,poses):
     # 夹具间及夹具对原环境完整精确检查，允许自身支架与阀体装配相接。
     coal=g.model.coal;violations=[];minimum=1e9;count=0
     for i,a in enumerate(g.model.shapes):
      own=next((r for r in roots if a['path'].startswith(r+'/')),None)
      if not own:continue
      for j,b in enumerate(g.model.shapes):
       if b['robot'] or b['path'].startswith(own+'/') or b['path'].startswith('/World/ground_plane/'):continue
       if any(b['path'].startswith(r+'/')for r in roots)and j<=i:continue
       ta=poses.get(a['body'],np.eye(4));tb=poses.get(b['body'],np.eye(4));result=coal.DistanceResult()
       d=float(coal.distance(a['geometry'],coal.Transform3s(ta[:3,:3],ta[:3,3]),b['geometry'],coal.Transform3s(tb[:3,:3],tb[:3,3]),g.model.request,result));assert np.isfinite(d)
       count+=1;minimum=min(minimum,d)
       if d<.012:violations.append({'a':a['path'],'b':b['path'],'distance_m':d})
     return {'safe':not violations,'minimum_m':minimum,'pairs':count,'violations':violations}
    
    def switch(index):
     assert not executor.world.is_playing();_competing_controllers(executor)
     snaps=[capture(executor,r+'/Valve')for r in roots]
     for s in snaps:empty(s)
     directory=out/f'switch_{index+1}';directory.mkdir()
     targets=[np.array([-1.20,-1.80,.84]),np.array([-1.55,-1.80,.84]),np.array([-1.90,-1.80,.94])]
     targets[index]=np.array([-.35,-1.30,.94 if index==2 else .84])
     deltas={r:targets[i]-np.asarray(snaps[i]['fixed_anchor']['pose']['position'])for i,r in enumerate(roots)}
     assert all(abs(d[2])<1e-6 for d in deltas.values())
     for d in deltas.values():d[2]=0.
     g=ValveSafety(executor,directory=directory/'before_geometry');before=whole(g,g.poses);assert before['safe'],'原全身几何不安全'
     predicted={p:np.array(t,copy=True)for p,t in g.poses.items()}
     for r in roots:
      bodies={a['body']for a in g.model.shapes if a['path'].startswith(r+'/')}
      for b in bodies:assert b is not None;predicted[b][:3,3]+=deltas[r]
     check=whole(g,predicted);fixture=fixture_pairs(g,predicted)
     dump(directory/'preflight.json',{'whole_body':check,'fixture_environment':fixture,'deltas':{r:d.tolist()for r,d in deltas.items()},'operation':'paused_empty_fixture_relayout_not_robot_navigation'})
     assert check['safe'] and fixture['safe'],'新布局净空预检失败'
     native=executor.articulation._physics_view
     params={m:np.asarray(getattr(native,m)()).copy()for m in ['get_dof_position_targets','get_dof_velocity_targets','get_dof_stiffnesses','get_dof_dampings','get_dof_max_forces']}
     paths=[p for s in snaps for p in [s['fixed_anchor']['body'],s['wheel_joint']['body0'],s['wheel_joint']['body1']]]
     view=SimulationManager.get_physics_sim_view().create_rigid_body_view(paths)
     poses=np.asarray(view.get_transforms()).copy();initial=poses.copy()
     for k,p in enumerate(view.prim_paths):
      r=next(r for r in roots if str(p).startswith(r+'/'));poses[k,:3]+=deltas[r]
     ids=np.arange(view.count,dtype=np.uint32);mounts={s['fixed_anchor']['body']for s in snaps}
     kin=np.array([k for k,p in enumerate(view.prim_paths)if str(p)in mounts],np.uint32)
     dynamic=_dynamic_body_indices(view.prim_paths,mounts)
     # 不创建/删除碰撞体、不reset、不写机器人状态。USD与原生夹具目标一起平移，保留轴角。
     with Usd.EditContext(stage,stage.GetSessionLayer()):
      for r in roots:
       x=UsdGeom.Xformable(stage.GetPrimAtPath(r));ops=[op for op in x.GetOrderedXformOps()if op.GetOpName()=='xformOp:translate:sequence']
       op=ops[0]if ops else x.AddTranslateOp(opSuffix='sequence')
       old=np.asarray(op.Get(),float)if op.Get() is not None else np.zeros(3)
       op.Set(Gf.Vec3d(*(old+deltas[r]).tolist()))
     view.set_transforms(poses,ids)
     if len(dynamic):view.set_velocities(np.zeros((view.count,6)),dynamic)
     view.set_kinematic_targets(poses,kin)
     executor.world.play()
     try:
      for _ in range(24):executor.step()
     finally:executor.world.pause()
     assert native is executor.articulation._physics_view and native.check()
     for m,value in params.items():assert np.array_equal(value,np.asarray(getattr(native,m)())),m+' changed'
     after=[capture(executor,r+'/Valve')for r in roots]
     errors=[]
     for k,s in enumerate(after):
      empty(s);assert s['wheel_joint']['anchor_gap_mm']<.1 and s['wheel_joint']['off_axis_swing_deg']<.1
      assert np.linalg.norm(np.asarray(s['base_pose']['position'])-np.asarray(snaps[k]['base_pose']['position']))<.001
      for key,prior,current in [('mount',snaps[k]['fixed_anchor']['pose'],s['fixed_anchor']['pose']),('wheel',snaps[k]['geometry']['wheel_pose'],s['geometry']['wheel_pose'])]:
       e=float(np.linalg.norm(np.asarray(current['position'])-np.asarray(prior['position'])-deltas[roots[k]]));rot=float(np.degrees((Rotation.from_quat(current['orientation'],scalar_first=True)*Rotation.from_quat(prior['orientation'],scalar_first=True).inv()).magnitude()))
       assert e<.001 and rot<.1,(key,e,rot)
       errors.append({'valve':k+1,'body':key,'translation_error_m':e,'rotation_change_deg':rot})
     fresh=ValveSafety(executor,directory=directory/'after_geometry');post=whole(fresh,fresh.poses);pf=fixture_pairs(fresh,fresh.poses)
     assert post['safe'] and pf['safe'],'布局后验失败'
     assert set(g.model.data['collision_paths'])==set(fresh.model.data['collision_paths'])
     dump(directory/'result.json',{'success':True,'errors':errors,'whole_body':post,'fixture_environment':pf,'robot_parameters_unchanged':True,'collision_paths_unchanged':True,'world_reset':False,'robot_state_setters':[]})
     return after[index]
    return switch(index)
