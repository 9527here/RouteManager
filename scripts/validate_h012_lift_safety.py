"""实际重开升降修正版：读原生行程、往返、越限目标及实测全上半身净空。"""
import argparse,json,math,traceback,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('file');p.add_argument('--geometry',required=True);p.add_argument('--output',required=True);args=p.parse_args();source=Path(args.file).resolve();geo=Path(args.geometry).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'disable_viewport_updates':True,'extra_args':['--/app/renderer/enabled=false']})
try:
 import numpy as np,coal,omni.usd,omni.physx,itertools
 from scipy.spatial.transform import Rotation
 from pxr import Usd,UsdGeom,UsdPhysics,PhysicsSchemaTools
 from isaacsim.core.api import World
 from isaacsim.core.prims import Articulation
 meta=json.loads((geo/'torso_geometry.json').read_text());data=np.load(geo/'torso_geometry.npz');snap=json.loads((geo/'live_snapshot.json').read_text());pose0={path.rsplit('/',1)[-1]:pose for path,pose in zip(snap['current_body_paths'],snap['current_body_poses_xyzw'])}
 def matrix(pose):
  a=np.eye(4);a[:3,:3]=Rotation.from_quat(pose[3:7]).as_matrix();a[:3,3]=pose[:3];return a
 poses0={n:matrix(v) for n,v in pose0.items()}
 def model(v,f):
  vs=coal.StdVec_Vec3s();vs.extend(v);ts=coal.StdVec_Triangle();ts.extend([coal.Triangle(*map(int,x)) for x in f]);g=coal.BVHModelOBBRSS();g.beginModel(len(f),len(v));g.addSubModel(vs,ts);g.endModel();return g
 base=next(r for r in meta if r['body_name']=='base_link');v=data[base['key']+'_v'];f=data[base['key']+'_f'];parts=np.load(geo.parent.parent/'h012_side_lookdev_20261112/base_link_components.npz');chassis=model(v,f[~np.isin(parts['face_component'],[142,156,193,206,207])]);request=coal.DistanceRequest()
 moving=[]
 for r in meta:
  if r['body_name']=='base_link' or 'wheel' in r['body_name'] or 'caster' in r['body_name']:continue
  vertices=data[r['key']+'_v'];corners=np.array(list(itertools.product(*zip(vertices.min(0),vertices.max(0)))))
  moving.append((r['body_name'],r['key'],model(vertices,data[r['key']+'_f']),corners))
 chassis_vertices=v[np.unique(f[~np.isin(parts['face_component'],[142,156,193,206,207])])]
 chassis_corners=np.array(list(itertools.product(*zip(chassis_vertices.min(0),chassis_vertices.max(0)))))
 reports={}
 for hz in [240,60]:
  key=str(hz)+'hz';World.clear_instance();omni.usd.get_context().open_stage(str(source))
  for _ in range(3):app.update()
  stage=omni.usd.get_context().get_stage();root=stage.GetDefaultPrim();artroot=next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI));home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()));assert home['lift_joint']==0.
  heads={str(p.GetPath()) for p in stage.Traverse() if p.GetName() in ('head_link','head_yaw_link')};contacts=[]
  def on_contact(headers,data):
   for h in headers:
    a=[str(PhysicsSchemaTools.intToSdfPath(x)) for x in [h.actor0,h.actor1]]
    if heads.intersection(a) and h.num_contact_data:contacts.append(a)
  sub=omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contact)
  world=World(physics_dt=1/hz,rendering_dt=1/60,stage_units_in_meters=1.);world.reset();art=world.scene.add(Articulation(str(artroot.GetPath()),name='lift_'+key,reset_xform_properties=False));art.initialize()
  names=list(art.dof_names);expected=np.array([home[n] for n in names]);lift=names.index('lift_joint');yaw=names.index('head_yaw_joint');pitch=names.index('head_pitch_joint');limits=np.asarray(art._physics_view.get_dof_limits()).reshape(-1,2);assert np.allclose(limits[lift],[-.48,0],atol=1e-7)
  followers={str(p.GetPath()) for p in stage.Traverse() if any(s.startswith('PhysxMimicJointAPI:') for s in p.GetAppliedSchemas())};controlled=np.array([i for i,n in enumerate(names) if str(art._physics_view.dof_paths[0][i]) not in followers and not (n.startswith('caster_') or n.endswith('_wheel_joint'))],np.int32)
  body_names=list(art.body_names);qrows=[];brows=[];labels=[];clearance=[];holds=[];last=expected.copy();world.play()
  def query(poses):
   current={name:matrix(pose) for name,pose in zip(body_names,poses)};base_delta=current['base_link']@np.linalg.inv(poses0['base_link']);rows=[]
   base_box=chassis_corners@base_delta[:3,:3].T+base_delta[:3,3];blo,bhi=base_box.min(0),base_box.max(0)
   for name,meshkey,g,corners in moving:
    delta=current[name]@np.linalg.inv(poses0[name]);box=corners@delta[:3,:3].T+delta[:3,3];lo,hi=box.min(0),box.max(0)
    bound=float(np.linalg.norm(np.maximum(np.maximum(blo-hi,lo-bhi),0)))
    # 包围盒只作已分离形状的保守下界，接近时仍用真实三角形窄相复核。
    if bound>.02:d=bound;method='separated_bbox_lower_bound'
    else:
     result=coal.DistanceResult();d=float(coal.distance(g,coal.Transform3s(delta[:3,:3],delta[:3,3]),chassis,coal.Transform3s(base_delta[:3,:3],base_delta[:3,3]),request,result));method='exact_triangle_distance'
    rows.append({'body':name,'distance_m':d,'method':method})
   return min(rows,key=lambda r:r['distance_m'])
  def move(z,seconds,label,head=None):
   global last
   goal=expected.copy();goal[lift]=z
   if head:goal[[yaw,pitch]]=np.deg2rad(head)
   count=round(seconds*hz)
   for tick in range(count+round(1.*hz)):
    u=min(1.,(tick+1)/count);target=last+(goal-last)*u*u*(3-2*u);art.set_joint_position_targets(target[controlled][None,:],joint_indices=controlled);world.step(render=False)
    q=np.asarray(art.get_joint_positions()).reshape(-1).copy();poses=np.asarray(art._physics_view.get_link_transforms())[0].copy();assert np.isfinite(q).all() and np.isfinite(poses).all();assert -.4802<=q[lift]<=.0002,(key,label,q[lift]);qrows.append(q);brows.append(poses);labels.append(label)
    if tick%max(1,hz//10)==0:
     near=query(poses);clearance.append({'time':len(qrows)/hz,'phase':label,'lift_actual_m':float(q[lift]),**near});assert near['distance_m']>.015,(key,label,near)
   clipped=float(np.clip(z,-.48,0));assert abs(q[lift]-clipped)<.002,(key,label,q[lift],clipped)
   holds.append({'phase':label,'requested_lift_m':z,'actual_lift_m':float(q[lift]),'body_poses_xyzw':poses.tolist()});print('LIFT_PHASE',key,label,float(q[lift]),'gap',clearance[-1]['distance_m'],flush=True);last=goal
  move(0.,.8,'最低位保持')
  move(-.24,3.,'中位')
  move(-.48,3.,'最高位')
  move(-.48,2.,'最高位左转低头',[-15,60])
  move(-.48,2.,'最高位右转低头',[15,60])
  move(-.48,2.,'最高位恢复头部')
  move(0.,4.,'下降到最低位')
  move(.7,1.5,'请求下降700mm，验证下端硬限位')
  move(-.7,4.,'请求上升700mm，验证上端硬限位')
  move(0.,4.,'返回默认姿态')
  world.pause();q=np.asarray(qrows);result={'status':'passed','source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'hz':hz,'seconds':len(q)/hz,'native_lift_limits_m':limits[lift].tolist(),'actual_lift_range_m':[float(q[:,lift].min()),float(q[:,lift].max())],'minimum_clearance_lower_bound_m':min(r['distance_m'] for r in clearance),'head_contact_events':len(contacts),'geometry_samples':len(clearance),'controlled_only_leaders':True,'initial_pose_from_usd':True,'file_modified':False,'holds':[{k:v for k,v in r.items() if k!='body_poses_xyzw'} for r in holds]}
  assert len(contacts)==0,contacts[:10]
  reports[key]=result;(out/'lift_native_validation.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2));(out/('clearance_'+key+'.json')).write_text(json.dumps(clearance,ensure_ascii=False,indent=2));np.savez_compressed(out/('motion_'+key+'.npz'),q=q,body_poses=np.asarray(brows),names=np.array(names),body_names=np.array(body_names),phases=np.array(labels));(out/('holds_'+key+'.json')).write_text(json.dumps({'body_names':body_names,'holds':holds},ensure_ascii=False,indent=2));world.stop();sub=None
 assert len(reports)==2;(out/'passed.txt').write_text('60/240Hz 升降往返/两端越限/最高位转头/真实反馈净空通过。')
except Exception:(out/'failure.txt').write_text(traceback.format_exc());raise
finally:app.close()
