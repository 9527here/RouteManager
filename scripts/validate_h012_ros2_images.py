"""只打开USD并Play，验证ROS2图像与状态；不创建World、不重建Graph或控制器。"""
import argparse,json,sys,sysconfig,time,traceback,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('file');p.add_argument('--manifest',required=True);p.add_argument('--output',required=True);args=p.parse_args();source=Path(args.file).resolve();manifest=json.loads(Path(args.manifest).read_text())[source.name];out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
extra=['--enable','isaacsim.ros2.bridge','--/exts/isaacsim.physics.newton/auto_switch_on_startup=false']
if 'mobile' in source.name:extra+=['--enable','omni.graph.scriptnode','--/app/omni.graph.scriptnode/enable_opt_in=false']
app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,'renderer':'RayTracedLighting','extra_args':extra})
try:
 import numpy as np,omni.usd,omni.timeline,omni.graph.core as og
 from isaacsim.core.simulation_manager import SimulationManager
 SimulationManager.switch_physics_engine('physx')
 from PIL import Image
 from pxr import Usd,UsdGeom,UsdLux,Gf,UsdShade,Sdf
 sys.path.insert(0,str(Path(sysconfig.get_paths()['purelib'])/'isaacsim/exts/isaacsim.ros2.core/humble/rclpy'))
 import rclpy
 from rclpy.qos import qos_profile_sensor_data
 from sensor_msgs.msg import Image as RosImage,JointState,CameraInfo
 rclpy.init();node=rclpy.create_node('h012_ros2_image_acceptance');context=omni.usd.get_context();context.open_stage(str(source))
 for _ in range(5):app.update()
 stage=context.get_stage();root=next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'));graph=str(root.GetPath())+'/ROS2/Graph'
 stage.SetEditTarget(stage.GetSessionLayer());studio='/RosGraphReview';stage.DefinePrim(studio,'Xform');light=UsdLux.DomeLight.Define(stage,studio+'/Dome');light.CreateIntensityAttr(1000.)
 latest={};counts={};subs=[]
 def callback(key):
  def receive(m):latest[key]=m;counts[key]=counts.get(key,0)+1
  return receive
 subs.append(node.create_subscription(JointState,'/rm65_robot/sim/joint_states',callback('state'),10))
 for c in manifest['cameras']:
  subs.append(node.create_subscription(RosImage,c['rgb_topic'],callback(c['name']),qos_profile_sensor_data));subs.append(node.create_subscription(CameraInfo,c['info_topic'],callback(c['name']+'_info'),10))
 pub=node.create_publisher(JointState,'/rm65_robot/sim/right_arm/control/joint_states',10);timeline=omni.timeline.get_timeline_interface();timeline.play()
 def update(frames):
  for _ in range(frames):
   app.update()
   for spin in range(12):rclpy.spin_once(node,timeout_sec=0.)
 update(100);assert 'state' in latest,counts
 assert not any(c['name'] in latest for c in manifest['cameras']),counts
 initial_positions=dict(zip(latest['state'].name,latest['state'].position));n='right_arm_6_joint';msg=JointState();msg.name=[n];msg.position=[initial_positions[n]-.12]
 start=time.monotonic()
 while pub.get_subscription_count()<1 and time.monotonic()-start<5:update(10)
 pub.publish(msg);update(160);now=dict(zip(latest['state'].name,latest['state'].position));assert abs(now[n]-msg.position[0])<.01,(now[n],msg.position[0])
 reports=[]
 for c in manifest['cameras']:
  # 固定在各相机光轴前放置临时色块，避免空地面图像低方差造成误判。
  targets=studio+'/Targets_'+c['role'];stage.DefinePrim(targets,'Xform');camera=stage.GetPrimAtPath(c['path']);world=UsdGeom.XformCache().GetLocalToWorldTransform(camera)
  for i,(offset,color) in enumerate([((-.14,0,-.65),(.7,.01,.01)),((.14,0,-.65),(.01,.02,.7)),((0,.18,-.65),(.01,.6,.02))]):
   cube=UsdGeom.Cube.Define(stage,targets+'/Cube'+str(i));cube.CreateSizeAttr(.18);UsdGeom.Xformable(cube).AddTranslateOp().Set(world.Transform(Gf.Vec3d(*offset)));mat=UsdShade.Material.Define(stage,targets+'/Mat'+str(i));shader=UsdShade.Shader.Define(stage,targets+'/Mat'+str(i)+'/Surface');shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat)
  og.Controller.set(og.Controller.attribute(c['enable_node']+'.inputs:value'),True)
  start=time.monotonic()
  while c['name'] not in latest and time.monotonic()-start<35:update(10)
  assert c['name'] in latest,(c['name'],counts);m=latest[c['name']];assert [m.width,m.height]==c['resolution'];assert m.header.frame_id==c['frame']
  data=np.frombuffer(m.data,dtype=np.uint8);channels=m.step//m.width;raw=data.reshape(m.height,m.step)[:,:m.width*channels].reshape(m.height,m.width,channels)[:,:,:3].copy();assert raw.mean()>8 and raw.std()>6,(c['name'],raw.mean(),raw.std());Image.fromarray(raw).save(out/(c['name']+'.png'))
  info=latest[c['name']+'_info'];assert info.header.frame_id==m.header.frame_id and [info.width,info.height]==[m.width,m.height]
  og.Controller.set(og.Controller.attribute(c['enable_node']+'.inputs:value'),False);update(20);before=counts.get(c['name'],0);update(35);after=counts.get(c['name'],0)
  reports.append({'name':c['name'],'resolution':c['resolution'],'encoding':m.encoding,'image_frame':m.header.frame_id,'image_timestamp':{'sec':m.header.stamp.sec,'nanosec':m.header.stamp.nanosec},'info_k':list(info.k),'info_d':list(info.d),'info_model':info.distortion_model,'mean':float(raw.mean()),'std':float(raw.std()),'message_count_after_disable_before':before,'message_count_after_disable_after':after,'stopped_publishing_when_disabled':after==before})
  (out/'rgb_validation.json').write_text(json.dumps({'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'cameras':reports,'uses_world':False,'external_robot_controller':False,'graph_rebuilt':False,'status':'running'},ensure_ascii=False,indent=2));print('ROS2_RGB_PASSED',reports[-1],flush=True)
  # 不删除测试目标，避免PRIM_DELETION使原生物理视图失效。
  stage.GetPrimAtPath(targets).GetAttribute('visibility').Set('invisible') if stage.GetPrimAtPath(targets).HasAttribute('visibility') else UsdGeom.Imageable(stage.GetPrimAtPath(targets)).MakeInvisible()
 # 图像开关运行后仍测试关节控制，排除只剩画面的失效状态。
 latest_q=dict(zip(latest['state'].name,latest['state'].position));msg.position=[initial_positions[n]];pub.publish(msg);update(150);final=dict(zip(latest['state'].name,latest['state'].position));assert abs(final[n]-initial_positions[n])<.01,(final[n],initial_positions[n])
 timeline.stop();assets={Path(layer.realPath).name:hashlib.sha256(Path(layer.realPath).read_bytes()).hexdigest() for layer in stage.GetUsedLayers() if not layer.anonymous and Path(layer.realPath).is_relative_to(source.parent)};result={'status':'passed','source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'asset_sha256':assets,'uses_world':False,'external_robot_controller':False,'graph_rebuilt':False,'initial_rendering_disabled':True,'control_after_camera_toggles':True,'cameras':reports};(out/'rgb_validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));(out/'passed.txt').write_text('USD直接Play，ROS2图像和控制验证通过');node.destroy_node();rclpy.shutdown()
except Exception:(out/'failure.txt').write_text(traceback.format_exc());raise
finally:app.close()
