"""为已验独立右臂复制并裁剪设备桥v2图；不改变任何机械或光学参数。"""
import argparse,hashlib,json,re,shutil,traceback
from pathlib import Path

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True);w=a.output.parent/'work';w.mkdir(exist_ok=True)
 from isaacsim import SimulationApp
 app=SimulationApp({'headless':True,'hide_ui':True,'disable_viewport_updates':True,'extra_args':['--enable','isaacsim.ros2.bridge','--enable','omni.graph.scriptnode','--/app/renderer/enabled=false']})
 try:build(a,w)
 except Exception:(w/'build_failure.txt').write_text(traceback.format_exc());raise
 finally:app.close()

def build(a,w):
 from pxr import Usd,UsdPhysics,UsdGeom,Sdf,Vt
 import numpy as np
 def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
 original={str(f.relative_to(a.source)):sha(f) for f in a.source.rglob('*.usd')}
 shutil.copytree(a.source/'components',a.output/'components',dirs_exist_ok=True)
 shutil.copy2(a.source/'humanoid_robot.usd',a.output/'humanoid_robot.usd');shutil.copy2(a.source/'rm65_right_arm_gripper.usd',a.output/'rm65_right_arm_gripper.usd');shutil.copy2(a.source/'run.sh',a.output/'run.sh')
 f=a.output/'rm65_right_arm_gripper.usd';s=Usd.Stage.Open(str(f.resolve()));root=s.GetDefaultPrim();rp=str(root.GetPath());old=Usd.Stage.Open(str((a.source/'humanoid_dual_arms.usd').resolve()));flat=old.Flatten();src=Usd.Stage.Open(flat);sr=src.GetDefaultPrim();sp=str(sr.GetPath());oa=next(p for p in src.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI));na=next(p for p in s.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI));ob=next(p for p in src.Traverse() if p.GetName()=='right_arm_base_link');nb=next(p for p in s.Traverse() if p.GetName()=='right_arm_base_link')
 def signature():
  h=hashlib.sha256()
  for p in s.TraverseAll():
   if '/ROS2' in str(p.GetPath()):continue
   if not (p.IsA(UsdGeom.Gprim) or p.HasAPI(UsdPhysics.RigidBodyAPI) or p.IsA(UsdPhysics.Joint) or p.IsA(UsdGeom.Camera)):continue
   h.update((str(p.GetPath())+p.GetTypeName()+repr(p.GetAppliedSchemas())).encode())
   for attr in p.GetAttributes():
    if attr.HasAuthoredValueOpinion():h.update((str(attr.GetPath())+repr(attr.Get())).encode())
   for rel in p.GetRelationships():h.update((str(rel.GetPath())+repr(rel.GetTargets())).encode())
  return h.hexdigest()
 before=signature();assert Sdf.CopySpec(flat,sp+'/ROS2',s.GetRootLayer(),rp+'/ROS2');graph=s.GetPrimAtPath(rp+'/ROS2/Graph');removed=[]
 for p in list(graph.GetChildren()):
  if re.search(r'(^|_)left($|_)',p.GetName()):removed.append(p.GetName());s.RemovePrim(p.GetPath())
 mapping={str(ob.GetPath()):str(nb.GetPath()),str(oa.GetPath()):str(na.GetPath()),sp:rp}
 def remap(value):
  text=str(value)
  for old,new in sorted(mapping.items(),key=lambda x:len(x[0]),reverse=True):
   if text==old or text.startswith(old+'/') or text.startswith(old+'.'):return new+text[len(old):]
  return text
 for p in Usd.PrimRange(s.GetPrimAtPath(rp+'/ROS2')):
  for attr in p.GetAttributes():
   if attr.GetConnections():attr.SetConnections([Sdf.Path(remap(x)) for x in attr.GetConnections()])
   if not attr.HasAuthoredValueOpinion():continue
   value=attr.Get();typ=str(attr.GetTypeName())
   if typ in ['string','token'] and isinstance(value,str) and remap(value)!=value:attr.Set(remap(value))
   elif typ in ['token[]','string[]'] and value is not None:attr.Set([remap(v) for v in value])
  for rel in p.GetRelationships():rel.SetTargets([Sdf.Path(remap(t)) for t in rel.GetTargets()])
 # 世界FixedJoint是正确的固定基座根，但TransformTree节点不会从关节prim展开刚体树。
 # 按实际physics:body0/body1分组，显式读取每组父子刚体，保留原生TF发布与真实物理变换。
 gp=rp+'/ROS2/Graph';groups={};seen=set()
 bodies=[p for p in s.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
 for p in s.Traverse():
  if not p.IsA(UsdPhysics.Joint):continue
  joint=UsdPhysics.Joint(p);parents=joint.GetBody0Rel().GetTargets();children=joint.GetBody1Rel().GetTargets()
  if not children:continue
  assert len(children)==1 and len(parents)<=1 and children[0] not in seen
  seen.add(children[0]);groups.setdefault(str(parents[0]) if parents else '',[]).append(children[0])
 assert seen=={p.GetPath() for p in bodies}
 for index,(parent,children) in enumerate(groups.items()):
  read=gp+'/ReadTF_%02d'%index;pub=gp+'/PublishTF_%02d'%index
  assert Sdf.CopySpec(s.GetRootLayer(),gp+'/ReadTransforms',s.GetRootLayer(),read)
  assert Sdf.CopySpec(s.GetRootLayer(),gp+'/Transforms',s.GetRootLayer(),pub)
  reader=s.GetPrimAtPath(read);reader.GetRelationship('inputs:targetPrims').SetTargets(children);reader.GetRelationship('inputs:parentPrim').SetTargets([Sdf.Path(parent)] if parent else [])
  reader.GetAttribute('inputs:execIn').SetConnections([Sdf.Path(gp+'/StateRate.outputs:execOut')])
  for attr in s.GetPrimAtPath(pub).GetAttributes():
   if attr.GetConnections():attr.SetConnections([Sdf.Path(str(x).replace(gp+'/ReadTransforms.',read+'.')) for x in attr.GetConnections()])
 s.RemovePrim(gp+'/ReadTransforms');s.RemovePrim(gp+'/Transforms')
 pose=s.GetPrimAtPath(rp+'/ROS2/Graph/PoseFeedback');topics=json.loads(pose.GetAttribute('inputs:topicsJson').Get());pose.GetAttribute('inputs:topicsJson').Set(json.dumps({'right':topics['right']}));pose.GetAttribute('inputs:identity').Set('right_arm');pose.GetAttribute('inputs:script').Set((Path(__file__).parent/'h012_pose_feedback_embedded.py').read_text())
 for p in Usd.PrimRange(s.GetPrimAtPath(rp+'/ROS2')):
  for attr in p.GetAttributes():
   if attr.GetConnections():attr.SetConnections([x for x in attr.GetConnections() if s.GetAttributeAtPath(x)])
  for rel in p.GetRelationships():
   assert all(s.GetPrimAtPath(t.GetPrimPath()) for t in rel.GetTargets()),(rel.GetPath(),rel.GetTargets())
 for attr in sr.GetAttributes():
  n=attr.GetName()
  if n.startswith('routeManager:ros2') or n in ['routeManager:tfIsolation','routeManager:legacyCompatibility','routeManager:physicsExecution']:
   value=attr.Get()
   if n=='routeManager:ros2DofOrder':value=root.GetAttribute('routeManager:homeJointNames').Get()
   root.CreateAttribute(n,attr.GetTypeName(),custom=attr.IsCustom()).Set(value)
 root.CreateAttribute('routeManager:scriptedFeedbackTopics',Sdf.ValueTypeNames.TokenArray,custom=True).Set(list(topics['right'].values()))
 root.GetAttribute('assembly:scope').Set('single right arm, CTAG2F120 and wrist D435; embedded ROS2 device bridge v2')
 graph.SetDisplayName('ros2_graph')
 for p in graph.GetChildren():p.SetDisplayName(p.GetName())
 assert before==signature(),'mechanical or optical parameter changed'
 s.GetRootLayer().Save()
 # 整机不引用双臂躯干载体，交付中不保留无用组件。
 carrier=a.output/'components/dual_arm_carrier.usd';carrier.unlink()
 run=a.output/'run.sh';text=run.read_text().replace("choices=['full','dual']","choices=['full','right']").replace('full整机，dual双臂','full整机，right单右臂').replace("'humanoid_dual_arms.usd'","'rm65_right_arm_gripper.usd'").replace("a.model=='dual'","a.model=='right' and not stage.GetPrimAtPath('/Lighting')");run.write_text(text)
 assert original=={str(f.relative_to(a.source)):sha(f) for f in a.source.rglob('*.usd')}
 report={'status':'passed','source_single_sha256':original['rm65_right_arm_gripper.usd'],'right_sha256':sha(f),'full_sha256':sha(a.output/'humanoid_robot.usd'),'unchanged_mechanical_optical_signature':before,'node_count':len(graph.GetChildren()),'removed_left_nodes':removed,'source_articulation':str(oa.GetPath()),'new_articulation':str(na.GetPath()),'source_bare_mass_model':'official base/J1-J5; official J6 + CAD attachments; vendor gripper separately','runtime_external_files':False}
 (w/'build_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));print('RIGHT_ROS2_BUILT',report['node_count'],flush=True)

if __name__=='__main__':main()
