"""按厂家develop闭环机构作者化USD原生闭合铰链；保留7个线性mimic/侧。"""
import argparse,json,hashlib,math,shutil,traceback,importlib.util,xml.etree.ElementTree as ET
from pathlib import Path

def main():
 p=argparse.ArgumentParser(description=__doc__)
 for n in ['source','output','vendor-directory']:p.add_argument('--'+n,type=Path,required=True)
 a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True);w=a.output.parent/'work';w.mkdir(exist_ok=True)
 from isaacsim import SimulationApp
 app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,'disable_viewport_updates':True,'extra_args':['--/app/renderer/enabled=false']})
 try:build(a,w)
 except Exception:(w/'build_failure.txt').write_text(traceback.format_exc());raise
 finally:app.close()

def build(a,w):
 import numpy as np
 from scipy.spatial.transform import Rotation
 from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,Sdf,Gf
 spec=importlib.util.spec_from_file_location('vendor_ctag120',a.vendor_directory/'120gripper_kinematics.py');vendor=importlib.util.module_from_spec(spec);spec.loader.exec_module(vendor);vendor_test=vendor.self_test();urdf=ET.parse(a.vendor_directory/'crt_ctag2f120.urdf').getroot();closed=vendor.fk_from_theta(vendor.THETA_MAX_DEG);qmax=math.radians(vendor.THETA_MAX_DEG)
 def angles(q):
  result=vendor.fk_from_theta(max(0.,min(vendor.THETA_MAX_DEG,vendor.THETA_MAX_DEG-math.degrees(q))));main=math.radians(result['BE_rotation_deg']-closed['BE_rotation_deg']);inner=math.radians((result['BE_rotation_deg']-result['CE_rotation_deg'])-(closed['BE_rotation_deg']-closed['CE_rotation_deg']));return {'R2':q,'Right_Main':main,'Left_Main':-main,'R1':inner,'L1':inner}
 def frames(q):
  values=angles(q);js={j.get('name'):j for j in urdf.findall('joint')};world={'base_link':np.eye(4)}
  def val(n):
   if n in values:return values[n]
   m=js[n].find('mimic');v=0. if m is None else val(m.get('joint'))*float(m.get('multiplier','1'))+float(m.get('offset','0'));values[n]=v;return v
  for j in js.values():
   o=j.find('origin');t=np.eye(4);t[:3,3]=list(map(float,o.get('xyz').split()));t[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy').split()))).as_matrix();r=np.eye(4)
   if j.get('type')!='fixed':r[:3,:3]=Rotation.from_rotvec(np.array(list(map(float,j.find('axis').get('xyz').split())))*val(j.get('name'))).as_matrix()
   world[j.find('child').get('link')]=world[j.find('parent').get('link')]@t@r
  return world,values
 def mapped(name,side,kind):
  suffix='_joint' if kind=='joint' else '_link';name=name.replace('_Link','')
  if name=='R2' and kind=='joint':return side+'_gripper_joint'
  if name=='base_link':return side+'_gripper_link'
  special={'R1':'right_1','R2':'right_2','R3':'right_3','L1':'left_1','L2':'left_2','L3':'left_3'};return side+'_gripper_'+special.get(name,name.lower())+suffix
 zero,_=frames(0.);shutil.copytree(a.source,a.output,dirs_exist_ok=True);reports={}
 def quat(rot):
  q=Rotation.from_matrix(rot).as_quat();return Gf.Quatf(float(q[3]),Gf.Vec3f(*map(float,q[:3])))
 def protected(stage):
  h=hashlib.sha256()
  for p in stage.TraverseAll():
   if not (p.IsA(UsdGeom.Mesh) or p.HasAPI(UsdPhysics.RigidBodyAPI) or p.IsA(UsdGeom.Camera)):continue
   for v in p.GetAttributes():
    if v.GetName().startswith('xformOp') and any(p.GetName().endswith(t) for t in ['_gripper_right_main_link','_gripper_left_main_link','_gripper_right_1_link','_gripper_left_1_link']):continue
    if v.HasAuthoredValueOpinion():h.update((str(v.GetPath())+repr(v.Get())).encode())
  return h.hexdigest()
 for filename in ['humanoid_robot.usd','rm65_right_arm_gripper.usd']:
  file=a.output/filename;s=Usd.Stage.Open(str(file.resolve()));root=next(p for p in s.Traverse() if p.HasAttribute('routeManager:ros2Namespace'));gp=str(root.GetPath())+'/ROS2/Graph';before=protected(s);body={p.GetName():p for p in s.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)};joints={p.GetName():p for p in s.Traverse() if p.IsA(UsdPhysics.Joint)};sides=['right'] if filename.startswith('rm65') else ['left','right'];home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()));loops=[];removed=[]
  for side in sides:
   q=home[side+'_gripper_joint'];default,newq=frames(q)
   for j in urdf.findall('joint'):
    if j.get('type')=='fixed':continue
    p=joints[mapped(j.get('name'),side,'joint')];limit=j.find('limit');joint=UsdPhysics.RevoluteJoint(p);joint.GetLowerLimitAttr().Set(math.degrees(float(limit.get('lower'))));joint.GetUpperLimitAttr().Set(math.degrees(float(limit.get('upper'))))
    if j.get('name') not in ['Right_Main','Left_Main','R1','L1']:continue
    for schema in list(p.GetAppliedSchemas()):
     if schema.startswith('PhysxMimicJointAPI:'):p.RemoveAPI(PhysxSchema.PhysxMimicJointAPI,schema.split(':',1)[1]);removed.append(p.GetName())
    child=j.find('child').get('link');parent=j.find('parent').get('link');local=np.linalg.inv(default[parent])@default[child];bp=body[mapped(child,side,'link')];xf=UsdGeom.Xformable(bp);xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(Gf.Matrix4d(local.T.tolist()));home[p.GetName()]=newq[j.get('name')]
    p.GetAttribute('state:angular:physics:position').Set(math.degrees(newq[j.get('name')]))
    assert not p.HasAPI(UsdPhysics.DriveAPI,'angular'),'closure joints must remain passive, not independently actuated'
   for short,inner in [('R1_Link','Right_in_Link'),('L1_Link','Left_in_Link')]:
    # 厂家C-E 65mm杆的末端铰接：局部端点来自URDF闭合零位，避免引入推测尺寸。
    local=np.linalg.inv(zero[short])@zero[inner];path=str(root.GetPath())+'/Physics/'+side+'_gripper_'+('right' if short.startswith('R') else 'left')+'_closure_joint';joint=UsdPhysics.RevoluteJoint.Define(s,path);joint.CreateBody0Rel().SetTargets([body[mapped(short,side,'link')].GetPath()]);joint.CreateBody1Rel().SetTargets([body[mapped(inner,side,'link')].GetPath()]);joint.CreateAxisAttr('Z');joint.CreateLocalPos0Attr(Gf.Vec3f(*map(float,local[:3,3])));joint.CreateLocalRot0Attr(quat(local[:3,:3]));joint.CreateLocalPos1Attr(Gf.Vec3f(0.));joint.CreateLocalRot1Attr(Gf.Quatf(1.));joint.CreateExcludeFromArticulationAttr(True);joint.CreateCollisionEnabledAttr(False);loops.append(path)
   cache=UsdGeom.XformCache();Tbase=np.asarray(cache.GetLocalToWorldTransform(body[side+'_gripper_link'])).T
   for name in ['Right_Pad_Link','Left_Pad_Link']:
    actual=np.asarray(cache.GetLocalToWorldTransform(body[mapped(name,side,'link')])).T;expected=Tbase@default[name];assert np.max(abs(actual-expected))<3e-5,(side,name,np.max(abs(actual-expected)))
  root.GetAttribute('routeManager:homeJointPositions').Set([home[n] for n in root.GetAttribute('routeManager:homeJointNames').Get()]);model=json.loads(root.GetAttribute('routeManager:gripperStrokeModelJson').Get());model.update(q_max_rad=qmax,kinematic_source='manufacturer develop commit 0c1826ae285d4631e2e673227df1ba49ad5fcf8e; exact B-E-C two-circle closure',closure_implementation='passive PhysX revolute closure at R1/L1 free end; 7 native linear mimics per side; 4 old linear mimics removed',speed_calibrated=False)
  root.GetAttribute('routeManager:gripperStrokeModelJson').Set(json.dumps(model));pose=s.GetPrimAtPath(gp+'/PoseFeedback');pose.GetAttribute('inputs:gripperModelJson').Set(json.dumps(model));pose.GetAttribute('inputs:script').Set((Path(__file__).parent/'h012_pose_feedback_ctag120.py').read_text());root.CreateRelationship('routeManager:gripperClosureJoints',custom=True).SetTargets([Sdf.Path(x) for x in loops]);root.CreateAttribute('routeManager:gripperVendorUrdfSha256',Sdf.ValueTypeNames.String,custom=True).Set(hashlib.sha256((a.vendor_directory/'crt_ctag2f120.urdf').read_bytes()).hexdigest());assert protected(s)==before
  s.GetRootLayer().Save();reports[filename]={'sha256':hashlib.sha256(file.read_bytes()).hexdigest(),'closures':loops,'removed_incorrect_linear_mimics':removed,'remaining_mimics':7*len(sides),'protected_mass_mesh_optics_signature':before,'default_gripper_angles':{n:v for n,v in home.items() if 'gripper' in n}}
 (w/'native_closure_build.json').write_text(json.dumps({'status':'built_pending_physics_validation','vendor_self_test':vendor_test,'q_max_from_vendor_rad':qmax,'models':reports},ensure_ascii=False,indent=2));print('NATIVE_CTAG120_CLOSURE_BUILT',flush=True)

if __name__=='__main__':main()
