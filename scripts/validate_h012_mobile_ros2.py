"""新开移动整机场景，仅用ROS2 Twist控制并读原生物理与里程计。"""
import argparse,json,sys,sysconfig,time,traceback,hashlib
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('scene');p.add_argument('--output',required=True);args=p.parse_args();file=Path(args.scene).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,'disable_viewport_updates':True,'extra_args':['--enable','isaacsim.ros2.bridge','--enable','omni.graph.scriptnode','--/app/renderer/enabled=false','--/app/omni.graph.scriptnode/enable_opt_in=false','--/exts/isaacsim.physics.newton/auto_switch_on_startup=false','--/exts/isaacsim.core.simulation_manager/default_engine=physx']})
try:
 import numpy as np,omni.usd,omni.timeline,omni.graph.core as og
 from pxr import Usd,UsdGeom,UsdPhysics
 from isaacsim.core.simulation_manager import SimulationManager
 from isaacsim.core.prims import Articulation
 from scipy.spatial.transform import Rotation
 SimulationManager.switch_physics_engine('physx')
 sys.path.insert(0,str(Path(sysconfig.get_paths()['purelib'])/'isaacsim/exts/isaacsim.ros2.core/humble/rclpy'))
 import rclpy
 from geometry_msgs.msg import Twist
 from nav_msgs.msg import Odometry
 from std_msgs.msg import UInt32
 from sensor_msgs.msg import JointState
 from rosgraph_msgs.msg import Clock
 rclpy.init();node=rclpy.create_node('h012_mobile_validation');latest={};counts={}
 def callback(key):
  def receive(m):latest[key]=m;counts[key]=counts.get(key,0)+1
  return receive
 for key,typ,topic in [('status',UInt32,'/rm65_robot/sim/base/status'),('odom',Odometry,'/odom'),('state',JointState,'/rm65_robot/sim/joint_states'),('clock',Clock,'/clock')]:node.create_subscription(typ,topic,callback(key),10)
 pub=node.create_publisher(Twist,'/cmd_vel',10);omni.usd.get_context().open_stage(str(file));stage=omni.usd.get_context().get_stage();root=next(p for p in stage.Traverse() if p.HasAttribute('routeManager:baseMode') and p.GetAttribute('routeManager:baseMode').Get()=='mobile_swerve');base=next(p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI));assert not any(p.GetTypeName()=='OmniLidar' for p in stage.Traverse())
 omni.timeline.get_timeline_interface().play()
 for _ in range(50):
  app.update()
  for spin in range(16):rclpy.spin_once(node,timeout_sec=0.)
 art=Articulation(str(base.GetPath()),name='mobile_actual',reset_xform_properties=False);art.initialize();names=list(art.dof_names);assert names==list(root.GetAttribute('routeManager:ros2DofOrder').Get());modules=['front_left','front_right','rear_left','rear_right'];si=[names.index('caster_'+m+'_joint') for m in modules];wi=[names.index(m+'_wheel_joint') for m in modules];bi=list(art.body_names).index('base_link');rows=[];startwall=time.monotonic()
 def sample(label):
  pose=np.asarray(art._physics_view.get_link_transforms())[0,bi].copy();q=np.asarray(art.get_joint_positions()).reshape(-1).copy();v=np.asarray(art.get_joint_velocities()).reshape(-1).copy();assert np.isfinite(pose).all() and np.isfinite(q).all();rpy=Rotation.from_quat(pose[3:]).as_euler('xyz');assert max(abs(rpy[:2]))<.15,('车身倾角异常',rpy)
  stamp=latest['clock'].clock.sec+latest['clock'].clock.nanosec*1e-9 if 'clock' in latest else None;status={0:'零速停车',1:'行驶',2:'限速对舵/稳定',3:'指令超时停车',4:'手臂姿态互锁停车',5:'无效反馈'}.get(latest['status'].data,'未知') if 'status' in latest else ''
  record={'wall':time.monotonic()-startwall,'sim':stamp,'phase':label,'pose':pose.tolist(),'rpy':rpy.tolist(),'q_steer':q[si].tolist(),'v_wheels':v[wi].tolist(),'q_wheels':q[wi].tolist(),'status':status}
  for node_name,port_name,key in [('SteeringDrive','positionCommand','steer_target_rad'),('RollingDrive','velocityCommand','wheel_target_rad_s')]:
   try:record[key]=list(og.Controller.get(og.Controller.attribute(str(root.GetPath())+'/ROS2/Graph/'+node_name+'.inputs:'+port_name)))
   except Exception:pass
  if 'odom' in latest:
   p=latest['odom'].pose.pose.position;record['odom_position']=[p.x,p.y,p.z]
  rows.append(record);return record
 def run(label,command,seconds=1.,until_drive=False,until_stop=False):
  begin=time.monotonic();nextpub=begin;first=sample(label);drive_start=None
  # 重CAD在并行渲染时可能远慢于实时；动作由仿真时间验证，墙钟只作挂起上限。
  while time.monotonic()-begin<(180. if until_drive or until_stop else seconds):
   now=time.monotonic()
   if command is not None and now>=nextpub:
    m=Twist();m.linear.x=float(command[0]);m.linear.y=float(command[1]);m.angular.z=float(command[2]);pub.publish(m);nextpub=now+.04
   app.update()
   for _ in range(24):rclpy.spin_once(node,timeout_sec=0.)
   row=sample(label)
   if until_drive and row['status']=='行驶':
    if drive_start is None:drive_start=row['sim']
    elif row['sim'] is not None and row['sim']-drive_start>1.5:break
   if until_stop and now-begin>.6 and row['sim'] is not None:
    tail=[r for r in rows if r['phase']==label and r['sim'] is not None and r['sim']>=row['sim']-.3]
    if tail and row['sim']-tail[0]['sim']>.25:
     xy=np.ptp(np.array([r['pose'][:2] for r in tail]),axis=0);wheel=np.ptp(np.array([r['q_wheels'] for r in tail]),axis=0)
     if max(xy)<.002 and max(wheel)<.015:break
  last=rows[-1];delta=np.array(last['pose'][:3])-first['pose'][:3];result={'phase':label,'command':command,'delta_world_m':delta.tolist(),'yaw_change_rad':float((last['rpy'][2]-first['rpy'][2]+np.pi)%(2*np.pi)-np.pi),'last_status':last['status'],'wall_seconds':time.monotonic()-begin,'first':first,'last':last};print('MOBILE_PHASE',label,result['delta_world_m'],result['yaw_change_rad'],last['status'],flush=True);(out/'trajectory.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2));return result
 results=[];results.append(run('静止等待',None,.6))
 graph=str(root.GetPath())+'/ROS2/Graph';debug={'topics':node.get_topic_names_and_types(),'counts':counts.copy()}
 for n in ['DriveController','DriveStatus']:
  nodeobj=og.Controller.node(graph+'/'+n);debug[n]={a.GetName():{'value':str(a.Get()),'connections':[str(t) for t in a.GetConnections()]} for a in stage.GetPrimAtPath(graph+'/'+n).GetAttributes()}
  for field in (['outputs:status','outputs:phase','outputs:execOut'] if n=='DriveController' else ['inputs:data','inputs:messageName','inputs:topicName','inputs:nodeNamespace']):
   try:debug[n][field+'_runtime']=str(og.Controller.get(og.Controller.attribute(graph+'/'+n+'.'+field)))
   except Exception as e:debug[n][field+'_runtime']=str(e)
 (out/'og_debug.json').write_text(json.dumps(debug,ensure_ascii=False,indent=2))
 for label,command,axis,sign in [('前进',[.05,0,0],0,1),('后退',[-.05,0,0],0,-1),('左平移',[0,.05,0],1,1),('右平移',[0,-.05,0],1,-1)]:
  result=run(label,command,until_drive=True);results.append(result);assert result['last_status']=='行驶',(label,result)
  assert sign*result['delta_world_m'][axis]>.02,(label,result)
  if axis==1:assert abs(result['yaw_change_rad'])<.04,(label,result)
  results.append(run(label+'停车',[0,0,0],.6,until_stop=True))
 result=run('原地左转',[0,0,.12],until_drive=True);results.append(result);assert result['yaw_change_rad']>.06,result
 results.append(run('转向停车',[0,0,0],.6,until_stop=True))
 result=run('超时前驱动',[.05,0,0],until_drive=True);results.append(result);assert result['last_status']=='行驶',result;assert np.linalg.norm(result['delta_world_m'][:2])>.02,result
 result=run('停止发速度指令',None,1.,until_stop=True);results.append(result);assert '超时' in result['last_status'],result
 tail=[r for r in rows if r['wall']>rows[-1]['wall']-.25];span=np.ptp(np.array([r['pose'][:2] for r in tail]),axis=0);assert np.max(span)<.005,('超时停车后仍移动',span)
 origin=np.array(rows[0]['pose'][:3])-np.array(rows[0]['odom_position']);odom_error=max(np.linalg.norm(np.array(r['odom_position'])+origin-r['pose'][:3]) for r in rows if 'odom_position' in r)
 assert odom_error<.005,odom_error
 stop_checks=[]
 for phase in results:
  if '停车' not in phase['phase'] and phase['phase']!='停止发速度指令':continue
  end=phase['last']['sim'];tail=[r for r in rows if r['phase']==phase['phase'] and r['sim'] is not None and r['sim']>=end-.3];sim_window=end-tail[0]['sim'];xy=np.ptp(np.array([r['pose'][:2] for r in tail]),axis=0);wheel=np.ptp(np.array([r['q_wheels'] for r in tail]),axis=0)
  assert sim_window>.25 and max(xy)<.002 and max(wheel)<.015,(phase['phase'],sim_window,xy,wheel)
  stop_checks.append({'phase':phase['phase'],'sim_window_s':sim_window,'xy_span_m':xy.tolist(),'wheel_position_span_rad':wheel.tolist()})
 report={'status':'passed','scene_sha256':hashlib.sha256(file.read_bytes()).hexdigest(),'model_sha256':hashlib.sha256((file.parent/'h012_mobile_robot.usd').read_bytes()).hexdigest(),'physics_engine':SimulationManager.get_active_physics_engine(),'counts':counts,'phases':results,'stop_checks':stop_checks,'timeout_stop_xy_span_m':span.tolist(),'max_odom_vs_native_position_error_m':float(odom_error),'odom_origin_world_m':origin.tolist(),'raw_dofs':len(names),'lidar_included':False,'motion_commands':'ROS2 /cmd_vel only','position_teleports':False}
 (out/'mobile_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));(out/'passed.txt').write_text('ROS2自由底盘前后/左右平移/转向/超时停车通过');node.destroy_node();rclpy.shutdown()
except Exception:(out/'failure.txt').write_text(traceback.format_exc());raise
finally:
 omni.timeline.get_timeline_interface().stop()
 for _ in range(5):app.update()
 app.close()
