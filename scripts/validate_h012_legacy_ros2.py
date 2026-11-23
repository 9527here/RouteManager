"""验证参考robot包的兼容控制/反馈和旧相机话题，不执行旧包内脚本。"""
import argparse,json,sys,sysconfig,time,traceback,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('file');p.add_argument('--output',required=True);args=p.parse_args();source=Path(args.file).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,'renderer':'RayTracedLighting','extra_args':['--enable','isaacsim.ros2.bridge','--/exts/isaacsim.physics.newton/auto_switch_on_startup=false']})
try:
 import numpy as np,omni.usd,omni.timeline,omni.graph.core as og
 from pxr import Usd,UsdGeom,UsdLux,Sdf
 from isaacsim.core.simulation_manager import SimulationManager
 SimulationManager.switch_physics_engine('physx')
 sys.path.insert(0,str(Path(sysconfig.get_paths()['purelib'])/'isaacsim/exts/isaacsim.ros2.core/humble/rclpy'))
 import rclpy
 from sensor_msgs.msg import JointState,Image,CameraInfo
 from rclpy.qos import qos_profile_sensor_data
 rclpy.init();node=rclpy.create_node('legacy_h012_acceptance');latest={};counts={}
 def callback(key):
  def receive(m):latest[key]=m;counts[key]=counts.get(key,0)+1
  return receive
 for key,typ,topic,qos in [('state',JointState,'/robot/sim/joint_states',10),('left',JointState,'/robot/sim/driver/left_arm/joint_states',10),('right',JointState,'/robot/sim/driver/right_arm/joint_states',10),('image',Image,'/robot/sim/left_hand_camera/color/image_raw',qos_profile_sensor_data),('info',CameraInfo,'/robot/sim/left_hand_camera/color/camera_info',10)]:node.create_subscription(typ,topic,callback(key),qos)
 pubs={k:node.create_publisher(JointState,topic,10) for k,topic in [('arm','/robot/sim/driver/right_arm/joint_command'),('gripper','/robot/sim/driver/right_arm/gripper_command'),('modern_gripper','/rm65_robot/sim/right_arm/control/gripper')]}
 omni.usd.get_context().open_stage(str(source));stage=omni.usd.get_context().get_stage();stage.SetEditTarget(stage.GetSessionLayer());root=next(p for p in stage.Traverse() if p.HasAttribute('routeManager:ros2Namespace'));dome=UsdLux.DomeLight.Define(stage,'/LegacyTestLight');dome.CreateIntensityAttr(1000.)
 graph=str(root.GetPath())+'/ROS2/Graph';og.Controller.set(og.Controller.attribute(graph+'/Enable_left_hand_camera.inputs:value'),True);omni.timeline.get_timeline_interface().play()
 def update(n):
  for _ in range(n):
   app.update()
   for spin in range(16):rclpy.spin_once(node,timeout_sec=0.)
 start=time.monotonic()
 while ('state' not in latest or 'image' not in latest or any(pub.get_subscription_count()==0 for pub in pubs.values())) and time.monotonic()-start<30:update(10)
 assert all(k in latest for k in ['state','left','right','image','info']),counts
 assert len(latest['left'].name)==18 and 'left_gripper_right_2_joint' in latest['left'].name
 home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()));joints=[f'right_arm_{i}_joint' for i in range(1,7)];target=[home[n] for n in joints];target[-1]-=.08;msg=JointState();msg.name=joints;msg.position=target;pubs['arm'].publish(msg);update(140);state=dict(zip(latest['state'].name,latest['state'].position));assert abs(state['right_arm_6_joint']-target[-1])<.01
 msg=JointState();msg.name=['right_gripper_right_2_joint'];msg.position=[.2];pubs['gripper'].publish(msg);update(140);raw=dict(zip(latest['right'].name,latest['right'].position));assert abs(raw['right_gripper_right_2_joint']-.2)<.005,raw
 msg=JointState();msg.name=['gripper'];msg.position=[.05];pubs['modern_gripper'].publish(msg);update(140);state=dict(zip(latest['state'].name,latest['state'].position));assert .38<state['right_gripper_joint']<.40,state['right_gripper_joint']
 image=latest['image'];info=latest['info'];assert image.header.frame_id=='arm_left_optical_frame' and info.header.frame_id==image.header.frame_id;assert [image.width,image.height]==[640,480] and abs(info.k[0]-607.5989783)<.001
 result={'status':'passed','file':source.name,'sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'old_arm_api':True,'old_gripper_rad_api':True,'new_gripper_meter_api':True,'legacy_feedback_dofs_per_side':18,'legacy_gripper_name_alias':True,'camera_mode':'legacy_overlay_entry','legacy_rgb_topic':True,'image_frame':image.header.frame_id,'resolution':[image.width,image.height],'k':list(info.k),'message_counts':counts,'world_created_by_test':False,'controller_injected_by_test':False}
 (out/'legacy_validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));(out/'passed.txt').write_text('旧robot包接口与相机兼容验证通过');print('LEGACY_PASSED',result,flush=True);node.destroy_node();rclpy.shutdown()
except Exception:(out/'failure.txt').write_text(traceback.format_exc());raise
finally:app.close()
