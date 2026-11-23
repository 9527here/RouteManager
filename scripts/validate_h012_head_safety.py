"""重开实际交付文件验证头部两轴硬限位、组合运动和立柱碰撞A/B。"""
import argparse,json,math,traceback,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('file');p.add_argument('--output',required=True);args=p.parse_args();source=Path(args.file).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'disable_viewport_updates':True,'extra_args':['--/app/renderer/enabled=false']})
try:
 import numpy as np,omni.usd,omni.physx
 from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,PhysicsSchemaTools
 from isaacsim.core.api import World
 from isaacsim.core.prims import Articulation
 reports={}
 for mode,hz in [('limits',240),('limits',60),('collision_on',240),('collision_off',240)]:
  key=mode+'_'+str(hz)+'hz';World.clear_instance();omni.usd.get_context().open_stage(str(source))
  for _ in range(3):app.update()
  stage=omni.usd.get_context().get_stage();root=stage.GetDefaultPrim();bodies={p.GetName():p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
  artroot=next(p for p in bodies.values() if p.HasAPI(UsdPhysics.ArticulationRootAPI));head=bodies['head_link']
  assert head.HasAPI(PhysxSchema.PhysxContactReportAPI)
  joints={p.GetName():p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.RevoluteJoint)}
  if mode!='limits':UsdPhysics.RevoluteJoint(joints['head_pitch_joint']).GetLowerLimitAttr().Set(-12.)
  if mode=='collision_off':
   for p in Usd.PrimRange(head):
    if p.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Set(False)
  contacts=[]
  def on_contact(headers,data):
   for h in headers:
    if h.num_contact_data:
     actors=[str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.actor0,h.actor1)]
     if str(head.GetPath()) in actors:
      colliders=[str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.collider0,h.collider1)]
      contacts.append({'actors':actors,'colliders':colliders,'count':int(h.num_contact_data)})
  subscription=omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contact)
  world=World(physics_dt=1/hz,rendering_dt=1/60,stage_units_in_meters=1.);world.reset()
  art=world.scene.add(Articulation(str(artroot.GetPath()),name=key,reset_xform_properties=False));art.initialize()
  names=list(art.dof_names);home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()));expected=np.array([home[n] for n in names]);yaw=names.index('head_yaw_joint');pitch=names.index('head_pitch_joint')
  assert np.asarray(art.get_enabled_self_collisions()).all()
  limits=np.asarray(art._physics_view.get_dof_limits()).reshape(-1,2)
  assert np.allclose(limits[yaw],np.deg2rad([-15,15]),atol=1e-6)
  assert np.allclose(limits[pitch],np.deg2rad([-1,60] if mode=='limits' else [-12,60]),atol=1e-6)
  followers={str(p.GetPath()) for p in joints.values() if any(s.startswith('PhysxMimicJointAPI:') for s in p.GetAppliedSchemas())}
  controlled=np.array([i for i,n in enumerate(names) if str(art._physics_view.dof_paths[0][i]) not in followers and not (n.startswith('caster_') or n.endswith('_wheel_joint'))],np.int32)
  qrows=[];targets=[];labels=[];world.play();last=expected.copy();holds=[]
  def move(y,p,seconds,label,hold=.4):
   global last
   goal=expected.copy();goal[yaw]=math.radians(y);goal[pitch]=math.radians(p)
   count=round(seconds*hz)
   for tick in range(count+round(hold*hz)):
    u=min(1.,(tick+1)/count);target=last+(goal-last)*u*u*(3-2*u)
    art.set_joint_position_targets(target[controlled][None,:],joint_indices=controlled);world.step(render=False)
    q=np.asarray(art.get_joint_positions()).reshape(-1).copy();assert np.isfinite(q).all() and np.max(np.abs(q))<12.
    qrows.append(q);targets.append(target);labels.append(label)
    if mode=='limits':
     assert -15.15<=math.degrees(q[yaw])<=15.15,(key,'yaw',math.degrees(q[yaw]))
     assert -1.15<=math.degrees(q[pitch])<=60.15,(key,'pitch',math.degrees(q[pitch]))
   holds.append({'label':label,'requested_yaw_pitch_deg':[y,p],'measured_yaw_pitch_deg':np.rad2deg(q[[yaw,pitch]]).tolist()})
   print('HEAD_PHASE',key,label,holds[-1],len(contacts),flush=True);last=goal
  move(0,0,.8,'默认保持')
  if mode=='limits':
   for y,p in [(-15,0),(-15,60),(15,60),(15,0),(0,0)]:move(y,p,2.5,'组合边界运动')
   move(-25,-10,2.,'超限请求：左转/抬头');move(25,75,3.,'超限请求：右转/低头');move(0,0,3.,'恢复默认姿态',.8)
   assert abs(qrows[-1][yaw])<math.radians(.2) and abs(qrows[-1][pitch])<math.radians(.2),holds[-1]
  else:move(0,-10,2.5,'仅测试副本放宽俯仰到-12度，尝试撞立柱',1.5)
  q=np.asarray(qrows);rear=[r for r in contacts if any('/HeadSafetyColliders/Support_' in c for c in r['colliders'])]
  result={'status':'passed','source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'mode':mode,'hz':hz,'seconds':len(q)/hz,'head_native_self_collision':True,'head_contact_events':len(contacts),'rear_support_contact_events':len(rear),'sample_contacts':contacts[:10],
          'native_yaw_limits_deg':np.rad2deg(limits[yaw]).tolist(),'native_pitch_limits_deg':np.rad2deg(limits[pitch]).tolist(),'actual_yaw_range_deg':np.rad2deg([q[:,yaw].min(),q[:,yaw].max()]).tolist(),'actual_pitch_range_deg':np.rad2deg([q[:,pitch].min(),q[:,pitch].max()]).tolist(),'holds':holds,'product_file_modified':False,'test_only_limit_relaxation':mode!='limits'}
  reports[key]=result;(out/'head_native_validation.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2));np.savez_compressed(out/(key+'.npz'),q=q,targets=np.asarray(targets),labels=np.array(labels),names=np.array(names));world.stop();subscription=None
 assert reports['collision_on_240hz']['rear_support_contact_events']>0,reports['collision_on_240hz']
 assert reports['collision_on_240hz']['actual_pitch_range_deg'][0]>-6.
 assert reports['collision_off_240hz']['actual_pitch_range_deg'][0]<-9.
 assert reports['collision_off_240hz']['rear_support_contact_events']==0
 (out/'passed.txt').write_text('头部组合运动/原生限位60/240Hz通过；相同撞柱目标碰撞开/关A/B验证通过。')
except Exception:(out/'failure.txt').write_text(traceback.format_exc());raise
finally:app.close()
