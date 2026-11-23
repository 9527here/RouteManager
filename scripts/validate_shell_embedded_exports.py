"""在新Isaac6.2进程打开实际导出文件，不读取外部姿态/联动/相机JSON。"""
import argparse,json,math,traceback
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--output',required=True);args=p.parse_args()
directory=Path(args.directory).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'disable_viewport_updates':True,'extra_args':['--/app/renderer/enabled=false']})
try:
 import numpy as np
 import omni.usd
 from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema
 from isaacsim.core.api import World
 from isaacsim.core.prims import Articulation
 reports={}
 cases=[('humanoid_folded.usd',240),('dual_arms_folded.usd',240),('left_arm_folded.usd',240),('right_arm_folded.usd',240),('humanoid_folded.usd',60)]
 for filename,hz in cases:
  key=Path(filename).stem+'_'+str(hz)+'hz'
  World.clear_instance();omni.usd.get_context().open_stage(str(directory/filename))
  for _ in range(3):app.update()
  stage=omni.usd.get_context().get_stage();root=stage.GetDefaultPrim()
  assert root and not any(p.GetTypeName() in ('RenderProduct','OmniGraph') for p in Usd.PrimRange(root))
  home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()))
  artroot=next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
  world=World(physics_dt=1/hz,rendering_dt=1/60,stage_units_in_meters=1.)
  # 旧Articulation.post_reset会把无驱动从动轴按drive target=0复位。
  # 先让PhysX直接从USD初始化，再包装句柄，模拟GUI打开后播放的原生初态。
  world.reset();art=world.scene.add(Articulation(str(artroot.GetPath()),name=key));art.initialize()
  names=list(art.dof_names);expected=np.array([home[n] for n in names]);initial=np.asarray(art.get_joint_positions()).reshape(-1).copy()
  (out/(key+'_initial.json')).write_text(json.dumps({'names':names,'initial':initial.tolist(),'expected':expected.tolist(),'error':(initial-expected).tolist()},indent=2))
  # 默认姿态由USD初始化，验证器没有调用set_joint_positions。
  assert np.isfinite(initial).all() and np.max(np.abs(initial-expected))<.02
  paths=list(art._physics_view.dof_paths[0]);indices={str(path):i for i,path in enumerate(paths)};native={}
  for i,path in enumerate(paths):
   prim=stage.GetPrimAtPath(path)
   for schema in prim.GetAppliedSchemas():
    if schema.startswith('PhysxMimicJointAPI:'):
     api=PhysxSchema.PhysxMimicJointAPI(prim,schema.split(':',1)[1]);source=api.GetReferenceJointRel().GetTargets()[0]
     native[i]=(indices[str(source)],-float(api.GetGearingAttr().Get()))
     assert not prim.HasAPI(UsdPhysics.DriveAPI,'angular')
  leaders=sorted({v[0] for v in native.values()});controlled=np.array([i for i,n in enumerate(names) if i not in native and not (n.startswith('caster_') or n.endswith('_wheel_joint'))],np.int32)
  qrows=[];targets=[];poses=[];phases=[];holds=[];last=.7;world.play()
  for label,seconds,goal in [('默认张开保持',.8,.7),('夹爪闭合',.8,0.),('闭合保持',.4,0.),('夹爪张开',.8,.7),('张开保持',.6,.7)]:
   count=round(seconds*hz)
   for tick in range(count):
    u=(tick+1)/count;angle=last+(goal-last)*u*u*(3-2*u);target=expected.copy()
    for leader in leaders:target[leader]=angle
    art.set_joint_position_targets(target[controlled].reshape(1,-1),joint_indices=controlled)
    world.step(render=False);q=np.asarray(art.get_joint_positions()).reshape(-1).copy()
    assert np.isfinite(q).all() and np.max(np.abs(q))<12.,key
    qrows.append(q);targets.append(target.copy());poses.append(np.asarray(art._physics_view.get_link_transforms()[0]).copy());phases.append(label)
   if last==goal:holds.append({'phase':label,'leader_error':float(max(abs(q[i]-goal) for i in leaders)),'other_error':float(max(abs(q[i]-expected[i]) for i in controlled if i not in leaders))})
   last=goal
  world.pause();q=np.asarray(qrows);target=np.asarray(targets)
  relation={names[i]:float(np.max(np.abs(q[:,i]-mult*q[:,leader]))) for i,(leader,mult) in native.items()}
  assert max(relation.values())<.005,(key,relation)
  assert max(row['leader_error'] for row in holds)<.005 and max(row['other_error'] for row in holds)<.01,(key,holds)
  cameras=[]
  for p in Usd.PrimRange(root):
   if not p.IsA(UsdGeom.Camera):continue
   assert stage.GetPrimAtPath(p.GetRelationship('routeManager:mountBody').GetTargets()[0])
   cameras.append({'path':str(p.GetPath()),'role':p.GetAttribute('routeManager:role').Get(),'stream':p.GetAttribute('routeManager:stream').Get(),'resolution':list(p.GetAttribute('routeManager:resolution').Get()),'calibrated':p.GetAttribute('routeManager:calibrated').Get()})
   if cameras[-1]['role']=='right_hand_camera' and cameras[-1]['stream']=='RGB':
    assert cameras[-1]['resolution']==[640,480] and abs(p.GetAttribute('omni:lensdistortion:opencvPinhole:fx').Get()-607.5989782638869)<.001
  result={'status':'passed','file':filename,'physics_hz':hz,'steps':len(q),'seconds':len(q)/hz,'raw_dofs':len(names),'links':len(art.body_names),'native_constraints':len(native),'initial_max_error':float(np.max(np.abs(initial-expected))),'max_native_relation_error_rad':max(relation.values()),'holds':holds,'cameras':cameras,'external_json_read':False,'joint_positions_set_by_script':False,'followers_commanded':False,'finite':True}
  reports[key]=result;np.savez_compressed(out/(key+'.npz'),q=q,targets=target,poses=np.asarray(poses),names=np.array(names),body_paths=np.array(art._physics_view.link_paths[0]),phases=np.array(phases))
  (out/'native_validation.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2));print('EXPORT_VALIDATED',key,result['initial_max_error'],result['max_native_relation_error_rad'],flush=True)
  world.stop()
except Exception:
 (out/'failure.txt').write_text(traceback.format_exc());raise
finally:app.close()
