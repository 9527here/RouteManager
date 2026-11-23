"""重开USD通过ROS2原生节点收发验证，不注入控制程序或重新建图。"""
import argparse,json,sys,sysconfig,time,traceback,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--output',required=True);p.add_argument('--files',nargs='+',default=['h012_full_robot.usd','h012_dual_arms.usd']);args=p.parse_args();directory=Path(args.directory).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,'disable_viewport_updates':True,'extra_args':['--enable','isaacsim.ros2.bridge','--/app/renderer/enabled=false']})
try:
 import numpy as np,omni.usd,coal
 from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema
 from scipy.spatial.transform import Rotation
 from isaacsim.core.api import World
 from isaacsim.core.prims import Articulation
 sys.path.insert(0,str(Path(sysconfig.get_paths()['purelib'])/'isaacsim/exts/isaacsim.ros2.core/humble/rclpy'))
 import rclpy
 from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
 from sensor_msgs.msg import JointState,CameraInfo
 from rosgraph_msgs.msg import Clock
 from std_msgs.msg import Float64
 from tf2_msgs.msg import TFMessage
 rclpy.init();node=rclpy.create_node('h012_usd_graph_acceptance');reports={}
 for filename in args.files:
  World.clear_instance();omni.usd.get_context().open_stage(str(directory/filename))
  for _ in range(3):app.update()
  stage=omni.usd.get_context().get_stage();root=stage.GetDefaultPrim();graph=str(root.GetPath())+'/ROS2/Graph';artroot=next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI));home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()));cameras=[p for p in Usd.PrimRange(root) if p.IsA(UsdGeom.Camera)]
  assert not any(p.GetAttribute('node:type').Get()=='omni.graph.scriptnode.ScriptNode' for p in Usd.PrimRange(root));assert not any(p.GetTypeName()=='RenderProduct' for p in Usd.PrimRange(root))
  world=World(physics_dt=1/240,rendering_dt=1/60,stage_units_in_meters=1.);world.reset();art=world.scene.add(Articulation(str(artroot.GetPath()),name=Path(filename).stem,reset_xform_properties=False));art.initialize();names=list(art.dof_names);expected=np.array([home[n] for n in names]);latest={};counts={};subscriptions=[];publishers={}
  pad_models={};cache=UsdGeom.XformCache()
  for p in Usd.PrimRange(root):
   if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName().endswith('_pad_link'):
    mesh=next(m for m in Usd.PrimRange(p) if m.IsA(UsdGeom.Mesh) and UsdGeom.Imageable(m).ComputeVisibility()!='invisible')
    geometry=UsdGeom.Mesh(mesh);v=np.asarray(geometry.GetPointsAttr().Get());f=np.asarray(geometry.GetFaceVertexIndicesAttr().Get()).reshape(-1,3);t=np.asarray(cache.GetLocalToWorldTransform(mesh)*cache.GetLocalToWorldTransform(p).GetInverse());v=v@t[:3,:3]+t[3,:3]
    vs=coal.StdVec_Vec3s();vs.extend(v);ts=coal.StdVec_Triangle();ts.extend([coal.Triangle(*map(int,x)) for x in f]);g=coal.BVHModelOBBRSS();g.beginModel(len(f),len(v));g.addSubModel(vs,ts);g.endModel();pad_models[p.GetName()]=g
  def physical_opening(side):
   poses={name:pose for name,pose in zip(art.body_names,np.asarray(art._physics_view.get_link_transforms())[0])};pair=[side+'_gripper_left_pad_link',side+'_gripper_right_pad_link'];objects=[]
   for name in pair:
    pose=poses[name];objects.append(coal.Transform3s(Rotation.from_quat(pose[3:]).as_matrix(),pose[:3]))
   result=coal.DistanceResult();return float(coal.distance(pad_models[pair[0]],objects[0],pad_models[pair[1]],objects[1],coal.DistanceRequest(),result))
  def callback(key):
   def receive(msg):latest[key]=msg;counts[key]=counts.get(key,0)+1
   return receive
  for key,typ,topic,qos in [('state',JointState,'/rm65_robot/sim/joint_states',10),('clock',Clock,'/clock',10),('tf',TFMessage,'/tf',10),('static',TFMessage,'/tf_static',QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))]:subscriptions.append(node.create_subscription(typ,topic,callback(key),qos))
  camera_meta={}
  for camera in cameras:
   name=camera.GetName();role=camera.GetAttribute('routeManager:role').Get();topic='/rm65_robot/sim/'+name+'/color/camera_info';subscriptions.append(node.create_subscription(CameraInfo,topic,callback(name),10));camera_meta[name]={'role':role,'resolution':list(camera.GetAttribute('routeManager:resolution').Get())}
  for side in ['left','right']:
   for part in ['arm','gripper']:
    topic='/rm65_robot/sim/'+side+('_arm/control/gripper' if part=='gripper' else '_arm/control/joint_states');publishers[side+'_'+part]=node.create_publisher(JointState,topic,10)
   subscriptions.append(node.create_subscription(Float64,'/rm65_robot/sim/'+side+'_arm/feedback/gripper_opening',callback(side+'_opening'),10))
  if 'lift_joint' in names:publishers['lift']=node.create_publisher(JointState,'/rm65_robot/sim/lift/control/joint_states',10)
  world.play();qrows=[]
  def step(count):
   for _ in range(count):
    world.step(render=False)
    if _%8==0:app.update()
    
    for spin in range(8):rclpy.spin_once(node,timeout_sec=0.)
    q=np.asarray(art.get_joint_positions()).reshape(-1).copy();assert np.isfinite(q).all();qrows.append(q)
  start=time.monotonic()
  while ('state' not in latest or any(pub.get_subscription_count()<1 for pub in publishers.values())) and time.monotonic()-start<15:step(24);time.sleep(.01)
  (out/(Path(filename).stem+'_discovery.json')).write_text(json.dumps({'counts':counts,'subscriptions':{k:p.get_subscription_count() for k,p in publishers.items()},'topics':node.get_topic_names_and_types()},ensure_ascii=False,indent=2))
  assert 'state' in latest and all(p.get_subscription_count()>0 for p in publishers.values()),counts
  assert set(latest['state'].name)==set(names)
  def send(key,joint_names,positions):
   msg=JointState();msg.name=joint_names;msg.position=positions;publishers[key].publish(msg)
   for _ in range(3):rclpy.spin_once(node,timeout_sec=.01)
  phases=[]
  for side,opening in [('left',.03),('right',.05)]:
   send(side+'_gripper',['gripper'],[opening]);step(240);q=np.asarray(art.get_joint_positions()).reshape(-1);angle=float(q[names.index(side+'_gripper_joint')]);assert .05<angle<.65,(side,angle);assert abs(latest[side+'_opening'].data-opening)<.001,(side,latest[side+'_opening'])
   physical=physical_opening(side);assert abs(physical-opening)<.001,(side,physical,opening)
   phases.append({'side':side,'requested_opening_m':opening,'actual_opening_m':latest[side+'_opening'].data,'physical_pad_mesh_gap_m':physical,'actual_joint_rad':angle});print('ROS2_GRIPPER',filename,phases[-1],flush=True)
  for side,delta in [('left',.12),('right',-.12)]:
   n=side+'_arm_6_joint';target=home[n]+delta;send(side+'_arm',[n],[target]);step(240);q=np.asarray(art.get_joint_positions()).reshape(-1);actual=float(q[names.index(n)]);assert abs(actual-target)<.01,(n,actual,target);phases.append({'joint':n,'command_rad':target,'actual_rad':actual});print('ROS2_ARM',filename,phases[-1],flush=True)
  for side in ['left','right']:
   send(side+'_gripper',['gripper'],[.1]);step(180);angle=float(np.asarray(art.get_joint_positions()).reshape(-1)[names.index(side+'_gripper_joint')]);assert abs(angle-.7)<.005,(side,angle);assert .085<latest[side+'_opening'].data<.088
   physical=physical_opening(side);assert .085<physical<.088
   phases.append({'side':side,'requested_opening_m':.1,'actual_opening_m':latest[side+'_opening'].data,'physical_pad_mesh_gap_m':physical,'saturated_to_current_asset_limit':True})
   send(side+'_arm',[side+'_arm_6_joint'],[home[side+'_arm_6_joint']])
  if 'lift_joint' in names:
   send('lift',['lift_joint'],[-.03]);step(240);actual=float(np.asarray(art.get_joint_positions()).reshape(-1)[names.index('lift_joint')]);assert abs(actual+.03)<.003;phases.append({'lift_command_m':-.03,'actual_m':actual});send('lift',['lift_joint'],[0.]);step(180)
  assert counts.get('tf',0)>5 and counts.get('clock',0)>10 and counts.get('static',0)>0,counts
  for name,spec in camera_meta.items():
   assert name in latest,(name,counts);m=latest[name];assert [m.width,m.height]==spec['resolution'];spec.update(frame=m.header.frame_id,k=list(m.k),d=list(m.d),distortion_model=m.distortion_model)
   if 'wrist' in name:assert abs(m.k[0]-607.5989783)<.001 and len(m.d)==5,spec
   if 'chest' in name:assert abs(m.k[0]-369.4591369628906)<1e-6 and len(m.d)==8,spec
  q=np.asarray(qrows);paths=list(art._physics_view.dof_paths[0]);lookup={str(path):i for i,path in enumerate(paths)};errors=[]
  for i,path in enumerate(paths):
   p=stage.GetPrimAtPath(path)
   for schema in p.GetAppliedSchemas():
    if schema.startswith('PhysxMimicJointAPI:'):
     a=PhysxSchema.PhysxMimicJointAPI(p,schema.split(':',1)[1]);leader=lookup[str(a.GetReferenceJointRel().GetTargets()[0])];errors.append(float(np.abs(q[:,i]+float(a.GetGearingAttr().Get())*q[:,leader]+float(a.GetOffsetAttr().Get())).max()))
  assert len(errors)==22 and max(errors)<.005,max(errors)
  world.pause();reports[filename]={'status':'passed','sha256':hashlib.sha256((directory/filename).read_bytes()).hexdigest(),'message_counts':counts,'command_phases':phases,'cameras':camera_meta,'native_mimic_max_error_rad':max(errors),'dof_count':len(names),'camera_render_products_created':sum(p.GetTypeName()=='RenderProduct' for p in Usd.PrimRange(root)),'dds_domain':173,'ros2_graph_rebuilt_by_test':False,'external_controller_program':False,'sim_seconds':len(qrows)/240}
  (out/'core_validation.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2));np.savez_compressed(out/(Path(filename).stem+'_motion.npz'),q=q,names=np.array(names));world.stop()
  for sub in subscriptions:node.destroy_subscription(sub)
  for pub in publishers.values():node.destroy_publisher(pub)
  print('ROS2_CORE_PASSED',filename,counts,flush=True)
 node.destroy_node();rclpy.shutdown();assert len(reports)==len(args.files);(out/'passed.txt').write_text('原生ROS2 Graph通信、控制、TF与CameraInfo通过')
except Exception:(out/'failure.txt').write_text(traceback.format_exc());raise
finally:app.close()
