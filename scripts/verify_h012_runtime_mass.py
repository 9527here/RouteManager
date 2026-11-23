"""读取PhysX真实质量/COM/惯量，逐刚体与USD和新版CAD表交叉核验。"""
import argparse,hashlib,json,traceback,xml.etree.ElementTree as ET
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--files',nargs='+',type=Path,required=True);p.add_argument('--report',type=Path,required=True);p.add_argument('--gripper',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    for key in ['official','cad','assembly']:p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();a.output.parent.mkdir(parents=True,exist_ok=True)
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,'disable_viewport_updates':True,'extra_args':['--/app/renderer/enabled=false','--/exts/isaacsim.core.simulation_manager/default_engine=physx','--/exts/isaacsim.physics.newton/auto_switch_on_startup=false']})
    try:
        import numpy as np,omni.usd,omni.timeline
        from scipy.spatial.transform import Rotation
        from pxr import Usd,UsdPhysics,UsdUtils,Sdf
        from isaacsim.core.simulation_manager import SimulationManager
        SimulationManager.switch_physics_engine('physx');ledger=json.loads(a.report.read_text())['ledger'];results={};tl=omni.timeline.get_timeline_interface()
        # J6按整个CAD子连杆换坐标，不能再次叠加官方link_6的质量或惯量。
        def read_inertial(link):
            el=link.find('inertial');o=el.find('origin');r=Rotation.from_euler('xyz',list(map(float,o.get('rpy','0 0 0').split()))).as_matrix();v={k:float(v) for k,v in el.find('inertia').attrib.items()};I=np.array([[v['ixx'],v['ixy'],v['ixz']],[v['ixy'],v['iyy'],v['iyz']],[v['ixz'],v['iyz'],v['izz']]])
            return float(el.find('mass').get('value')),np.array(list(map(float,o.get('xyz').split()))),r@I@r.T
        official=ET.parse(a.official).getroot();cad=ET.parse(a.cad).getroot();assembly=json.loads(a.assembly.read_text());arm_expected={}
        for side,letter in [('left','Z'),('right','Y')]:
            for i in range(7):
                m,c,I=read_inertial(official.find("link[@name='%s']"%('base_link' if i==0 else 'link_%d'%i)))
                if i==6:
                    am,ac,ai=read_inertial(cad.find("link[@name='%s6']"%letter));T=np.linalg.inv(np.array(assembly['mounts'][side]['former_CAD_arm6_from_flange']));ac=T[:3,:3]@ac+T[:3,3];ai=T[:3,:3]@ai@T[:3,:3].T
                    m,c,I=am,ac,ai
                arm_expected[side+('_arm_base_link' if i==0 else '_arm_%d_link'%i)]=(m,c,I)
        gripper=ET.parse(a.gripper).getroot();gm={'base_link':'gripper_link'}
        for short,side in [('R','right'),('L','left')]:
            for number in [1,2,3]:gm[short+str(number)+'_Link']='gripper_'+side+'_'+str(number)+'_link'
        for link in gripper.findall('link'):
            name=link.get('name');leaf=gm.get(name,'gripper_'+name.lower().replace('_link','')+'_link');i=link.find('inertial');vals={k:float(v) for k,v in i.find('inertia').attrib.items()};t=np.array([[vals['ixx'],vals['ixy'],vals['ixz']],[vals['ixy'],vals['iyy'],vals['iyz']],[vals['ixz'],vals['iyz'],vals['izz']]]);rot=Rotation.from_euler('xyz',list(map(float,i.find('origin').get('rpy','0 0 0').split()))).as_matrix()
            for side in ['left','right']:ledger[side+'_'+leaf]={'mass_kg':float(i.find('mass').get('value')),'com_m':list(map(float,i.find('origin').get('xyz').split())),'inertia_com_kg_m2':(rot@t@rot.T).tolist()}
        for file in a.files:
            tl.stop();omni.usd.get_context().open_stage(str(file.resolve()));s=omni.usd.get_context().get_stage();s.SetEditTarget(s.GetSessionLayer())
            for p in s.Traverse():
                if p.GetName()=='ROS2':p.SetActive(False);break
            tl.play()
            for _ in range(120):app.update()
            root=next(p for p in s.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI));view=SimulationManager.get_physics_sim_view().create_articulation_view(str(root.GetPath()));names=list(view.shared_metatype.link_names);m=np.asarray(view.get_masses())[0];c=np.asarray(view.get_coms())[0];I=np.asarray(view.get_inertias())[0].reshape(-1,3,3);bodies={p.GetName():p for p in s.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)};errors=[]
            assert len(names)==len(bodies)
            for i,n in enumerate(names):
                api=UsdPhysics.MassAPI(bodies[n]);q=api.GetPrincipalAxesAttr().Get();R=Rotation.from_quat(list(q.GetImaginary())+[q.GetReal()]).as_matrix();target=R@np.diag(api.GetDiagonalInertiaAttr().Get())@R.T
                assert abs(m[i]-api.GetMassAttr().Get())<3e-6 and np.max(abs(c[i,:3]-np.asarray(api.GetCenterOfMassAttr().Get())))<2e-7 and np.max(abs(I[i]-target))<5e-7,(file,n,m[i],I[i],target)
                assert n in ledger,('unaccounted rigid body',n)
                expected=ledger[n];assert abs(m[i]-expected['mass_kg'])<3e-6 and np.max(abs(c[i,:3]-expected['com_m']))<2e-7 and np.max(abs(I[i]-expected['inertia_com_kg_m2']))<5e-7
                if n in arm_expected:
                    em,ec,ei=arm_expected[n];assert abs(m[i]-em)<3e-6 and np.max(abs(c[i,:3]-ec))<2e-7 and np.max(abs(I[i]-ei))<5e-7,('independent source check',file,n)
                errors.append({'link':n,'mass_kg':float(m[i]),'com_m':c[i,:3].tolist(),'max_inertia_error':float(np.max(abs(I[i]-target)))})
            layers,assets,missing=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(file.resolve())));assert not assets and not missing
            results[file.name]={'status':'passed','sha256':hashlib.sha256(file.read_bytes()).hexdigest(),'runtime_total_kg':float(np.asarray(m,dtype=float).sum()),'body_count':len(names),'runtime_parameters':errors,'missing_dependencies':0};print('RUNTIME_MASS_PASSED',file.name,results[file.name]['runtime_total_kg'],flush=True)
        a.output.write_text(json.dumps({'status':'passed','models':results,'independent_source_check':'official arm base/J1-J5; whole CAD Y6/Z6 replaces J6 with frame conversion, no extra official J6; vendor gripper','ROS_graph_disabled_in_session_for_mass_readback_only':True},ensure_ascii=False,indent=2))
    except Exception:a.output.with_suffix('.failure.txt').write_text(traceback.format_exc());raise
    finally:
        import omni.timeline
        omni.timeline.get_timeline_interface().stop();app.close()


if __name__=='__main__':main()
