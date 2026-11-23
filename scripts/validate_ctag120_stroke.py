"""直接Play候选USD，经ROS米制指令验证真实指垫网格间隙和全行程净空。"""
import argparse,json,sys,sysconfig,hashlib,traceback
from pathlib import Path

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--file',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
 from isaacsim import SimulationApp
 app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':960,'disable_viewport_updates':True,'extra_args':['--enable','isaacsim.ros2.bridge','--enable','omni.graph.scriptnode','--/app/omni.graph.scriptnode/enable_opt_in=false','--/app/renderer/enabled=false','--/exts/isaacsim.core.simulation_manager/default_engine=physx','--/exts/isaacsim.physics.newton/auto_switch_on_startup=false']})
 try:validate(a,app)
 except Exception:(a.output/'failure.txt').write_text(traceback.format_exc());raise
 finally:
  import omni.timeline
  omni.timeline.get_timeline_interface().stop();app.close()

def validate(a,app):
 import numpy as np,omni.usd,omni.timeline,coal
 from scipy.spatial.transform import Rotation
 from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema
 from isaacsim.core.simulation_manager import SimulationManager
 sys.path.insert(0,str(Path(sysconfig.get_paths()['purelib'])/'isaacsim/exts/isaacsim.ros2.core/humble/rclpy'))
 import rclpy
 from rclpy.qos import qos_profile_sensor_data
 from sensor_msgs.msg import JointState
 from geometry_msgs.msg import PoseStamped
 from tf2_msgs.msg import TFMessage
 SimulationManager.switch_physics_engine('physx');rclpy.init();node=rclpy.create_node('ctag120_mesh_acceptance');latest={};subs=[];pubs={};pose_frames=[]
 sides=['right'] if a.file.name.startswith('rm65') else ['left','right']
 def cb(side):
  def receive(m):latest[side]=m
  return receive
 for side in sides:
  pubs[side]=node.create_publisher(JointState,'/rm65_robot/sim/'+side+'_arm/control/gripper',10);subs.append(node.create_subscription(JointState,'/rm65_robot/sim/'+side+'_arm/feedback/gripper_joint_state',cb(side),qos_profile_sensor_data))
 context=omni.usd.get_context();context.open_stage(str(a.file.resolve()));s=context.get_stage();root=next(p for p in s.Traverse() if p.HasAttribute('routeManager:ros2Namespace'));artroot=next(p for p in s.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI));bodies={str(p.GetPath()):p for p in s.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)};cache=UsdGeom.XformCache();shapes=[];models={};pad_shapes={};jointpairs=set()
 for p in s.Traverse():
  if p.IsA(UsdPhysics.Joint):
   j=UsdPhysics.Joint(p);ids=j.GetBody0Rel().GetTargets()+j.GetBody1Rel().GetTargets()
   if len(ids)==2:jointpairs.add(frozenset(str(x) for x in ids))
 for p in Usd.PrimRange(root):
  if not p.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(p).ComputeVisibility()=='invisible':continue
  body=p
  while body and str(body.GetPath()) not in bodies:body=body.GetParent()
  if not body:continue
  g=UsdGeom.Mesh(p);vertices=np.asarray(g.GetPointsAttr().Get(),dtype=float);indices=np.asarray(g.GetFaceVertexIndicesAttr().Get()).reshape(-1,3);T=np.asarray(cache.GetLocalToWorldTransform(p)*cache.GetLocalToWorldTransform(body).GetInverse()).T;vertices=vertices@T[:3,:3].T+T[:3,3]
  digest=hashlib.sha256(vertices.tobytes()+indices.tobytes()).hexdigest()
  if digest not in models:
   vs=coal.StdVec_Vec3s();vs.extend(vertices);ts=coal.StdVec_Triangle();ts.extend([coal.Triangle(*map(int,f)) for f in indices]);geom=coal.BVHModelOBBRSS();geom.beginModel(len(indices),len(vertices));geom.addSubModel(vs,ts);geom.endModel();models[digest]=geom
  row={'path':str(p.GetPath()),'body':body.GetName(),'body_path':str(body.GetPath()),'points':vertices,'geom':models[digest],'center':(vertices.min(0)+vertices.max(0))/2,'half':np.ptp(vertices,axis=0)/2};shapes.append(row)
  if body.GetName().endswith('_pad_link'):pad_shapes[body.GetName()]=row
 model=json.loads(root.GetAttribute('routeManager:gripperStrokeModelJson').Get());tl=omni.timeline.get_timeline_interface();tl.play()
 def update(n,record=False):
  for _ in range(n):
   app.update()
   for spin in range(10):rclpy.spin_once(node,timeout_sec=0.)
   if record:pose_frames.append(np.asarray(view.get_link_transforms())[0].copy())
 update(120);view=SimulationManager.get_physics_sim_view().create_articulation_view(str(artroot.GetPath()));names=list(view.shared_metatype.dof_names);bi={n:i for i,n in enumerate(view.shared_metatype.link_names)};masses=np.asarray(view.get_masses(),dtype=float);home=np.asarray(view.get_dof_positions()).copy();base0=np.asarray(view.get_link_transforms())[0,bi[sides[0]+'_arm_base_link']].copy();assert len(names)==(18 if len(sides)==1 else 49)
 def command(width):
  for side in sides:
   m=JointState();m.name=['gripper'];m.position=[width];pubs[side].publish(m)
 def gap(side):
  x=np.asarray(view.get_link_transforms())[0];base=x[bi[side+'_gripper_link']];rb=Rotation.from_quat(base[3:]);world=[]
  for hand in ['right','left']:
   shape=pad_shapes[side+'_gripper_'+hand+'_pad_link'];body=x[bi[shape['body']]];v=Rotation.from_quat(body[3:]).apply(shape['points'])+body[:3];world.append(rb.inv().apply(v-base[:3]))
  return float(world[0][:,0].min()-world[1][:,0].max())
 def check(label,request):
  actual=np.asarray(view.get_dof_positions()).reshape(-1);assert np.isfinite(actual).all();rows=[]
  for side in sides:
   width=gap(side);feedback=latest[side].position[0];target=float(np.clip(request,0,.12));assert abs(width-target)<.0006,(side,label,request,width,target);assert abs(feedback-width)<.0003,(side,label,feedback,width)
   errors=[]
   for p in s.Traverse():
    for schema in p.GetAppliedSchemas():
     if not schema.startswith('PhysxMimicJointAPI:'):continue
     a=PhysxSchema.PhysxMimicJointAPI(p,schema.split(':',1)[1]);ref=s.GetPrimAtPath(a.GetReferenceJointRel().GetTargets()[0]).GetName();errors.append(abs(actual[names.index(p.GetName())]+float(a.GetGearingAttr().Get())*actual[names.index(ref)]+float(a.GetOffsetAttr().Get())))
   assert len(errors)==11*len(sides) and max(errors)<.003
   rows.append({'side':side,'request_m':request,'target_clamped_m':target,'actual_mesh_gap_m':width,'feedback_m':feedback,'leader_rad':float(actual[names.index(side+'_gripper_joint')]),'max_mimic_error_rad':float(max(errors))})
  print('WIDTH_CHECK',label,rows,flush=True);return {'label':label,'rows':rows}
 phases=[]
 for width in [0.,.02,.05,.08638049,.10,.12,.15,.10,.05,0.,-.01]:
  command(width);update(130,True);phases.append(check('step_'+str(width),width))
 # 两次完整缓慢开合，记录真实物理刚体，覆盖旧0.7rad上限之外的新行程。
 for width in list(np.linspace(0,.12,121))+list(np.linspace(.12,0,121)):
  command(float(width));update(2,True)
 command(.12);update(150,True);phases.append(check('sweep_full_open',.12));full_open=np.asarray(view.get_link_transforms())[0].copy();full_q=np.asarray(view.get_dof_positions()).reshape(-1).copy()
 # 只检查新增运动对非夹爪本体的外部净空；内部装配销轴/连杆接触另保留分类数据。
 moving=[i for i,x in enumerate(shapes) if any(x['body'].startswith(side+'_gripper_') for side in sides) and x['body'] not in [side+'_gripper_link' for side in sides]]
 fixed=[i for i,x in enumerate(shapes) if not any(x['body'].startswith(side+'_gripper') for side in sides)]
 poses=np.array(pose_frames);ids=np.array([bi[x['body']] for x in shapes]);pos=poses[:,ids,:3];rot=Rotation.from_quat(poses[:,ids,3:].reshape(-1,4)).as_matrix().reshape(len(poses),len(shapes),3,3);center=np.einsum('fsij,sj->fsi',rot,np.array([x['center'] for x in shapes]))+pos;extent=np.einsum('fsij,sj->fsi',np.abs(rot),np.array([x['half'] for x in shapes]));lo=center-extent;hi=center+extent
 pairs=np.array([(i,j) for i in moving for j in fixed]);aa,bb=pairs.T;bounds=np.linalg.norm(np.maximum(np.maximum(lo[:,aa]-hi[:,bb],lo[:,bb]-hi[:,aa]),0.),axis=2);order=np.argsort(bounds.ravel());minimum=float('inf');closest=None;queries=0
 for flat in order:
  frame,pair=divmod(int(flat),len(pairs))
  if bounds[frame,pair]>=minimum:break
  i,j=map(int,pairs[pair]);distance=coal.distance(shapes[i]['geom'],coal.Transform3s(rot[frame,i],pos[frame,i]),shapes[j]['geom'],coal.Transform3s(rot[frame,j],pos[frame,j]),coal.DistanceRequest(),coal.DistanceResult());queries+=1
  if distance<minimum:minimum=float(distance);closest={'frame':frame,'shape_a':shapes[i]['path'],'shape_b':shapes[j]['path'],'distance_m':minimum}
  if minimum<=0:break
 assert minimum>0,closest
 if len(sides)==1:assert np.max(abs(np.asarray(view.get_link_transforms())[0,bi['right_arm_base_link']]-base0))<1e-5
 # 保存真实姿态供后续渲染/内部机构三角网格核对，不保存到资产初始姿态。
 np.savez_compressed(a.output/'physical_motion.npz',poses=poses,full_open=full_open,full_q=full_q,names=np.array(names),body_names=np.array(list(bi)))
 tl.stop();update(5);tl.play();update(100);view=SimulationManager.get_physics_sim_view().create_articulation_view(str(artroot.GetPath()));command(.12);update(130);phases.append(check('stop_play_full_open',.12))
 result={'status':'passed','file':a.file.name,'sha256':hashlib.sha256(a.file.read_bytes()).hexdigest(),'sides':sides,'runtime_mass_kg':float(masses.sum()),'model':model,'phases':phases,'recorded_frames':len(poses),'external_clearance_minimum':closest,'exact_triangle_queries':queries,'source_geometry_unscaled':True,'ROS2_graph_not_rebuilt_by_test':True,'stop_play_checked':True,'physical_gap_source':'original visible pad triangles transformed by actual PhysX bodies; signed inner-face gap in gripper frame'};(a.output/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));print('CTAG120_STROKE_VALIDATED',a.file.name,closest,flush=True);node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
