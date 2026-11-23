"""本体用11-16 CAD；机械臂用官方参数，J6整体用CAD Y6/Z6物性替换。"""
import argparse,hashlib,json,shutil,traceback,xml.etree.ElementTree as ET
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for n in ['source','urdf','official','assembly','output']:p.add_argument('--'+n,type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True);work=a.output.parent/'work';work.mkdir(exist_ok=True)
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,'disable_viewport_updates':True,'extra_args':['--/app/renderer/enabled=false']})
    try:build(a,work)
    except Exception:(work/'failure.txt').write_text(traceback.format_exc());raise
    finally:app.close()


def build(a,work):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from pxr import Usd,UsdPhysics,PhysxSchema,Sdf,Gf
    cad=ET.parse(a.urdf).getroot();official=ET.parse(a.official).getroot();assembly=json.loads(a.assembly.read_text())
    def tf(e):
        t=np.eye(4)
        if e is not None:
            t[:3,3]=list(map(float,e.get('xyz','0 0 0').split()));t[:3,:3]=Rotation.from_euler('xyz',list(map(float,e.get('rpy','0 0 0').split()))).as_matrix()
        return t
    def inertial(link):
        i=link.find('inertial');m=float(i.find('mass').get('value'));t=tf(i.find('origin'));x={k:float(v) for k,v in i.find('inertia').attrib.items()}
        I=np.array([[x['ixx'],x['ixy'],x['ixz']],[x['ixy'],x['iyy'],x['iyz']],[x['ixz'],x['iyz'],x['izz']]])
        eig=np.linalg.eigvalsh(I);assert m>0 and min(eig)>0 and max(eig)<=sum(eig)-max(eig)+1e-9,(link.get('name'),m,eig)
        return m,t[:3,3],t[:3,:3]@I@t[:3,:3].T
    raw={l.get('name'):inertial(l) for l in cad.findall('link')}
    vendor={l.get('name'):inertial(l) for l in official.findall('link')}
    mapped={};ledger={};simple={'base_link':'base_link','SJ':'lift_top_link','XB':'torso_link','XBXJ':'chest_camera_link','TB':'head_yaw_link','TBFY':'head_link'}
    positions=['front_left','rear_left','front_right','rear_right']
    for i,pos in enumerate(positions,1):simple['ZX'+str(i)]='caster_'+pos+'_link';simple['CL'+str(i)]=pos+'_wheel_link'
    def register(cadname,name,t,method):
        m,c,I=raw[cadname];r=t[:3,:3];c=r@c+t[:3,3];I=r@I@r.T;mapped[name]=(m,c,I)
        ledger[name]={'cad_links':[cadname],'mass_kg':m,'com_m':c.tolist(),'inertia_com_kg_m2':I.tolist(),'usd_from_cad_frame':t.tolist(),'frame_method':method}
    for old,new in simple.items():register(old,new,np.eye(4),'same CAD link frame; no kinematic change')
    def combine(pieces):
        mass=sum(v[0] for v in pieces);com=sum(v[0]*v[1] for v in pieces)/mass;tensor=np.zeros((3,3))
        for mi,ci,Ii in pieces:
            q=ci-com;tensor+=Ii+mi*(np.dot(q,q)*np.eye(3)-np.outer(q,q))
        return mass,com,tensor
    official_arm_names=['base_link']+['link_%d'%i for i in range(1,7)]
    for side,letter in [('right','Y'),('left','Z')]:
        for i in range(7):
            name=side+('_arm_base_link' if i==0 else '_arm_%d_link'%i);source=official_arm_names[i]
            m,c,I=vendor[source];mapped[name]=(m,c.copy(),I.copy())
            ledger[name]={'cad_links':[],'official_links':[source],'mass_kg':m,'com_m':c.tolist(),'inertia_com_kg_m2':I.tolist(),'usd_from_cad_frame':None,'frame_method':'official RM65 link frame unchanged; official mass, COM and inertia','mass_policy':'official_arm'}
            if i==6:
                # Y6/Z6是第六关节的整个子连杆，含FB；不可当作纯附件再叠加官方link_6。
                frame=np.linalg.inv(np.asarray(assembly['mounts'][side]['former_CAD_arm6_from_flange']));r=frame[:3,:3];am,ac,ai=raw[letter+'6'];accessory=(am,r@ac+frame[:3,3],r@ai@r.T)
                m,c,I=accessory;mapped[name]=(m,c,I)
                ledger[name].update(cad_links=[letter+'6'],official_links=[],mass_kg=m,com_m=c.tolist(),inertia_com_kg_m2=I.tolist(),usd_from_cad_frame=frame.tolist(),frame_method='whole CAD terminal body replaces stock link_6; COM transformed, inertia about COM rotated; no mass aggregation',mass_policy='CAD_whole_terminal_link_no_official_j6_addition',components=[{'source':'CAD '+letter+'6 whole D435/FB/CT119 aggregate; FB internal BOM not supplied','mass_kg':m,'com_m':c.tolist(),'inertia_com_kg_m2':I.tolist()}])
    # 四个LD为base_link固定子结构，没有独立刚体；用平行轴定理合并，不能另加四遍。
    pieces=[raw['base_link']]
    for code in ['LD1','LD2','LD3','LD4']:
        j=next(j for j in cad.findall('joint') if j.find('child').get('link')==code);t=tf(j.find('origin'));m,c,I=raw[code];pieces.append((m,t[:3,:3]@c+t[:3,3],t[:3,:3]@I@t[:3,:3].T))
    m,c,I=combine(pieces)
    mapped['base_link']=(m,c,I);ledger['base_link'].update(cad_links=['base_link','LD1','LD2','LD3','LD4'],mass_kg=m,com_m=c.tolist(),inertia_com_kg_m2=I.tolist(),frame_method='fixed CAD LD mounts aggregated once using parallel-axis theorem')
    source_hashes={str(f.relative_to(a.source)):hashlib.sha256(f.read_bytes()).hexdigest() for f in a.source.rglob('*.usd')}
    for f in a.source.rglob('*'):
        if f.is_file():
            dest=a.output/f.relative_to(a.source);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(f,dest)
    mass_attrs={'physics:mass','physics:centerOfMass','physics:diagonalInertia','physics:principalAxes'}
    def signature(s):
        h=hashlib.sha256()
        for p in s.TraverseAll():
            for attr in p.GetAttributes():
                if attr.GetName() in mass_attrs or attr.GetName().startswith('assembly:mass'):continue
                if attr.HasAuthoredValueOpinion():h.update((str(attr.GetPath())+repr(attr.Get())).encode())
            for rel in p.GetRelationships():h.update((str(rel.GetPath())+repr(rel.GetTargets())).encode())
        return h.hexdigest()
    def usd_mass(p):
        api=UsdPhysics.MassAPI(p);q=api.GetPrincipalAxesAttr().Get();r=Rotation.from_quat(list(q.GetImaginary())+[q.GetReal()]).as_matrix();return float(api.GetMassAttr().Get()),np.array(api.GetCenterOfMassAttr().Get()),r@np.diag(api.GetDiagonalInertiaAttr().Get())@r.T
    results={}
    for filename in ['humanoid_robot.usd','humanoid_dual_arms.usd']:
        s=Usd.Stage.Open(str((a.output/filename).resolve()));before=signature(s);rows=[];bodies=[p for p in s.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)];oldtotal=sum(usd_mass(p)[0] for p in bodies)
        for p in bodies:
            name=p.GetName()
            if name not in mapped:continue
            mass,com,tensor=mapped[name];old=usd_mass(p);eig,axes=np.linalg.eigh(tensor)
            assert min(eig)>0
            if np.linalg.det(axes)<0:axes[:,0]*=-1
            q=Rotation.from_matrix(axes).as_quat();api=UsdPhysics.MassAPI.Apply(p);api.CreateMassAttr(mass);api.CreateCenterOfMassAttr(Gf.Vec3f(*com));api.CreateDiagonalInertiaAttr(Gf.Vec3f(*eig));api.CreatePrincipalAxesAttr(Gf.Quatf(q[3],Gf.Vec3f(*q[:3])))
            policy=ledger[name].get('mass_policy','CAD_body')
            p.CreateAttribute('assembly:massSource',Sdf.ValueTypeNames.String,custom=True).Set(policy+'; '+ledger[name]['frame_method']+'; independent gripper counted separately; official camera_* inertials excluded')
            p.CreateAttribute('assembly:massSourceUrdfSha256',Sdf.ValueTypeNames.String,custom=True).Set(hashlib.sha256(a.urdf.read_bytes()).hexdigest())
            p.CreateAttribute('assembly:massOfficialUrdfSha256',Sdf.ValueTypeNames.String,custom=True).Set(hashlib.sha256(a.official.read_bytes()).hexdigest())
            actual=usd_mass(p);assert abs(actual[0]-mass)<3e-6 and np.max(abs(actual[1]-com))<1e-7 and np.max(abs(actual[2]-tensor))<2e-7
            rows.append({'name':name,'old_mass_kg':old[0],'new_mass_kg':actual[0],'source':ledger[name]})
        assert before==signature(s),'non-mass property changed'
        total=sum(usd_mass(p)[0] for p in bodies);gripper=sum(usd_mass(p)[0] for p in bodies if '_gripper' in p.GetName())
        if filename=='humanoid_robot.usd':assert abs(total-(sum(v[0] for v in mapped.values())+gripper))<1e-5
        # 相机仅为挂载/光学prim；不能有额外相机刚体或脱离刚体的隐性MassAPI。
        camera_bodies=[str(p.GetPath()) for p in bodies if 'camera' in p.GetName() and p.GetName()!='chest_camera_link'];assert not camera_bodies,camera_bodies
        s.GetRootLayer().Save();results[filename]={'old_total_kg':oldtotal,'new_total_kg':total,'independent_grippers_total_kg':gripper,'updated_bodies':rows,'unchanged_non_mass_signature':before,'rigid_bodies':len(bodies),'sha256':hashlib.sha256((a.output/filename).read_bytes()).hexdigest()}
    assert source_hashes=={str(f.relative_to(a.source)):hashlib.sha256(f.read_bytes()).hexdigest() for f in a.source.rglob('*.usd')}
    report={'status':'passed','mass_policy':'official arm base and links 1-5; CAD Y6/Z6 whole terminal link replaces official link_6; CAD body; independent vendor gripper','source_urdf_sha256':hashlib.sha256(a.urdf.read_bytes()).hexdigest(),'official_urdf_sha256':hashlib.sha256(a.official.read_bytes()).hexdigest(),'CAD_link_count':len(raw),'all_CAD_inertia_positive_and_triangle_valid':True,'sum_CAD_mass_kg':sum(v[0] for v in raw.values()),'official_bare_arm_mass_kg':sum(vendor[n][0] for n in official_arm_names),'excluded_official_camera_links':{n:v[0] for n,v in vendor.items() if n not in official_arm_names},'ledger':ledger,'models':results,'notes':['CAD and vendor declared values, not hardware weighing','Y6/Z6 are whole CAD child-link aggregates, not proven pure additions; no extra official link_6 mass; FB internal BOM not supplied','LD2/LD4 are FOV-proxy CAD masses 0.00021268kg each, not verified physical lidar masses','arm kinematics stay official; source CAD geometry/zero-frame residual remains','gripper source masses retained independently; D435/CT119 included in CAD terminal aggregate, not added again','components keep original vendor reference inertials; assembly overrides carry whole CAD terminal mass properties']}
    (work/'mass_update_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));print('MASS_UPDATE_PASSED',{k:v['new_total_kg'] for k,v in results.items()},flush=True)


if __name__=='__main__':main()
