"""独立6.2进程重开交付USD；默认姿态、原生联动、官方角度限位与躯干后仰硬限位。"""
import argparse,hashlib,json,math,traceback
from pathlib import Path

p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--output',required=True);args=p.parse_args()
directory=Path(args.directory).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,'disable_viewport_updates':True,
                   'extra_args':['--/app/renderer/enabled=false']})
try:
 import numpy as np
 import omni.usd
 from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema
 from isaacsim.core.api import World
 from isaacsim.core.prims import Articulation
 reports={}
 for filename,hz in [('h012_full_robot.usd',240),('h012_dual_arms.usd',240),('h012_full_robot.usd',60),('h012_dual_arms.usd',60)]:
  key=Path(filename).stem+'_'+str(hz)+'hz'
  World.clear_instance();omni.usd.get_context().open_stage(str(directory/filename))
  for _ in range(3):app.update()
  stage=omni.usd.get_context().get_stage();root=stage.GetDefaultPrim()
  home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()))
  artroot=next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
  cameras=[p for p in Usd.PrimRange(root) if p.IsA(UsdGeom.Camera)]
  assert len(cameras)==(7 if 'full' in filename else 2)
  assert all(p.GetAttribute('routeManager:stream').Get()=='RGB' for p in cameras)
  assert all(UsdGeom.Imageable(p).ComputeVisibility()=='invisible' for p in cameras)
  assert not any(p.GetTypeName() in ('RenderProduct','OmniGraph') for p in Usd.PrimRange(root))
  world=World(physics_dt=1/hz,rendering_dt=1/60,stage_units_in_meters=1.)
  # 先原生初始化，后包装物理句柄；不向机器人写任何初始q或软件mimic。
  world.reset();art=world.scene.add(Articulation(str(artroot.GetPath()),name=key,reset_xform_properties=False));art.initialize()
  names=list(art.dof_names);expected=np.array([home[n] for n in names]);initial=np.asarray(art.get_joint_positions()).reshape(-1).copy()
  assert np.isfinite(initial).all() and np.max(np.abs(initial-expected))<.02
  limits=np.asarray(art._physics_view.get_dof_limits()).reshape(-1,2)
  for side in ['left','right']:
   for axis,degrees in enumerate([178,130,135,178,128,360],1):
    assert np.allclose(limits[names.index(f'{side}_arm_{axis}_joint')],np.deg2rad([-degrees,degrees]),atol=1e-6)
  paths=list(art._physics_view.dof_paths[0]);lookup={str(p):i for i,p in enumerate(paths)};native={}
  for i,path in enumerate(paths):
   prim=stage.GetPrimAtPath(path)
   for schema in prim.GetAppliedSchemas():
    if schema.startswith('PhysxMimicJointAPI:'):
     api=PhysxSchema.PhysxMimicJointAPI(prim,schema.split(':',1)[1]);leader=lookup[str(api.GetReferenceJointRel().GetTargets()[0])]
     native[i]=(leader,-float(api.GetGearingAttr().Get()),-float(api.GetOffsetAttr().Get()))
     assert not prim.HasAPI(UsdPhysics.DriveAPI,'angular')
  assert len(native)==22
  leaders=sorted({v[0] for v in native.values()});assert len(leaders)==2
  controlled=np.array([i for i,n in enumerate(names) if i not in native and not (n.startswith('caster_') or n.endswith('_wheel_joint'))],np.int32)
  qrows=[];targets=[];phases=[];holds=[];last=.7;world.play()
  def step(target,label):
   art.set_joint_position_targets(target[controlled].reshape(1,-1),joint_indices=controlled)
   world.step(render=False)
   q=np.asarray(art.get_joint_positions()).reshape(-1).copy()
   assert np.isfinite(q).all() and np.max(np.abs(q))<12.,key
   qrows.append(q);targets.append(target.copy());phases.append(label)
   return q
  for label,seconds,goal in [('默认张开保持',.8,.7),('夹爪闭合',.8,0.),('闭合保持',.4,0.),('夹爪张开',.8,.7),('张开保持',.6,.7)]:
   count=round(seconds*hz)
   for tick in range(count):
    u=(tick+1)/count;angle=last+(goal-last)*u*u*(3-2*u);target=expected.copy()
    for leader in leaders:target[leader]=angle
    q=step(target,label)
   if last==goal:
    holds.append({'phase':label,'leader_error_rad':float(max(abs(q[i]-goal) for i in leaders)),
                  'other_error_rad_m':float(max(abs(q[i]-expected[i]) for i in controlled if i not in leaders))})
   last=goal
  hardstop=None
  if 'torso_pitch_joint' in names:
   torso=names.index('torso_pitch_joint');assert limits[torso,1]==0.
   samples=[]
   for _ in range(hz):
    target=expected.copy();target[torso]=math.radians(5.)
    for leader in leaders:target[leader]=.7
    q=step(target,'请求后仰5度，验证0度硬限位');samples.append(float(q[torso]))
    assert q[torso]<math.radians(.1),'躯干越过禁止后仰边界'
   hardstop={'commanded_backward_deg':5.,'usd_upper_limit_deg':0.,'native_upper_limit_rad':float(limits[torso,1]),
             'maximum_measured_backward_deg':float(math.degrees(max(samples))),'maximum_numerical_tolerance_deg':.05}
   assert max(samples)<math.radians(.05),hardstop
   for _ in range(round(.4*hz)):step(expected.copy(),'恢复默认目标')
  world.pause();q=np.asarray(qrows);target=np.asarray(targets)
  relation={names[i]:float(np.max(np.abs(q[:,i]-mult*q[:,leader]-offset))) for i,(leader,mult,offset) in native.items()}
  assert max(relation.values())<.005,(key,relation)
  assert max(r['leader_error_rad'] for r in holds)<.005 and max(r['other_error_rad_m'] for r in holds)<.01,(key,holds)
  result={'status':'passed','file':filename,'sha256':hashlib.sha256((directory/filename).read_bytes()).hexdigest(),
          'physics_hz':hz,'seconds':len(q)/hz,'steps':len(q),'raw_dofs':len(names),'links':len(art.body_names),
          'native_constraints':len(native),'initial_max_error_rad_m':float(np.max(np.abs(initial-expected))),
          'max_native_relation_error_rad':max(relation.values()),'holds':holds,'torso_backward_hardstop':hardstop,
          'rgb_cameras':len(cameras),'external_json_read':False,'initial_joint_positions_written_by_script':False,
          'software_mimic_used':False,'followers_commanded':False,'arm_limits_match_official':True}
  reports[key]=result
  np.savez_compressed(out/(key+'.npz'),q=q,targets=target,names=np.array(names),phases=np.array(phases),initial=initial,expected=expected)
  (out/'native_validation.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2))
  print('DELIVERY_VALIDATED',key,result['initial_max_error_rad_m'],result['max_native_relation_error_rad'],hardstop,flush=True)
  world.stop()
 assert len(reports)==4
except Exception:
 (out/'failure.txt').write_text(traceback.format_exc());raise
finally:app.close()
