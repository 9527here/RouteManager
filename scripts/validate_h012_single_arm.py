"""独立打开单臂USD，验证固定基座、官方FK、原生联动和多角度渲染。"""
import argparse,asyncio,hashlib,json,time,traceback,xml.etree.ElementTree as ET
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--file',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--official-urdf',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':960,'renderer':'RayTracedLighting',
                       'extra_args':['--/exts/isaacsim.core.simulation_manager/default_engine=physx',
                                     '--/exts/isaacsim.physics.newton/auto_switch_on_startup=false']})
    try:validate(a,app)
    except Exception:(a.output/'failure.txt').write_text(traceback.format_exc());raise
    finally:
        import omni.timeline
        omni.timeline.get_timeline_interface().stop()
        for _ in range(4):app.update()
        app.close()


def validate(a,app):
    import numpy as np,carb,omni.usd,omni.timeline
    from PIL import Image
    from scipy.spatial.transform import Rotation
    from pxr import Usd,UsdGeom,UsdPhysics,UsdUtils,PhysxSchema,Sdf
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.rendering_manager import ViewportManager
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    import omni.kit.renderer_capture
    original=hashlib.sha256(a.file.read_bytes()).hexdigest();SimulationManager.switch_physics_engine('physx')
    settings=carb.settings.get_settings();settings.set('/rtx/post/tonemap/op',4);settings.set('/rtx/post/dlss/execMode',2)
    omni.usd.get_context().open_stage(str(a.file.resolve()))
    for _ in range(8):app.update()
    stage=omni.usd.get_context().get_stage();stage.SetEditTarget(stage.GetSessionLayer());root=stage.GetDefaultPrim()
    side='right' if 'right' in a.file.stem else 'left'
    bodyprims=[p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    jointprims=[p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)]
    artroot=next(p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    assert sum(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in stage.Traverse())==1
    assert artroot.GetName()==side+'_fixed_base_joint'
    assert len(set(p.GetName() for p in bodyprims+jointprims))==len(bodyprims+jointprims)
    cameras=[p for p in Usd.PrimRange(root) if p.IsA(UsdGeom.Camera)];assert len(cameras)==1
    assert not any('OmniGraph' in p.GetTypeName() or p.GetName()=='ROS2' for p in Usd.PrimRange(root))
    home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()))
    xml=ET.parse(a.official_urdf).getroot();chain=[xml.find("joint[@name='joint_%d']"%i) for i in range(1,7)]
    def fk(q):
        t=np.eye(4)
        for j,v in zip(chain,q):
            o=j.find('origin');m=np.eye(4);m[:3,3]=list(map(float,o.get('xyz').split()));m[:3,:3]=Rotation.from_euler('xyz',list(map(float,o.get('rpy').split()))).as_matrix()
            r=np.eye(4);r[:3,:3]=Rotation.from_rotvec(np.array(list(map(float,j.find('axis').get('xyz').split())))*v).as_matrix();t=t@m@r
        return t
    timeline=omni.timeline.get_timeline_interface();timeline.play()
    def update(n):
        for _ in range(n):app.update()
    update(120)
    assert SimulationManager.get_active_physics_engine()=='physx' and not SimulationManager.is_gpu_dynamics_enabled()
    def bind():
        view=SimulationManager.get_physics_sim_view().create_articulation_view(str(artroot.GetPath()))
        return view,list(view.shared_metatype.dof_names),{n:i for i,n in enumerate(view.shared_metatype.link_names)}
    view,names,body=bind();assert len(names)==18 and bool(view.shared_metatype.fixed_base)
    def qs():return dict(zip(names,np.asarray(view.get_dof_positions()).reshape(-1)))
    def transforms():
        values=np.asarray(view.get_link_transforms())[0];result={}
        for n,i in body.items():
            t=np.eye(4);t[:3,3]=values[i,:3];t[:3,:3]=Rotation.from_quat(values[i,3:]).as_matrix();result[n]=t
        return result
    def command(values):
        targets=np.asarray(view.get_dof_position_targets()).copy()
        for n,v in values.items():targets[0,names.index(n)]=v
        view.set_dof_velocities(np.asarray(view.get_dof_velocities()).copy(),np.array([0],dtype=np.int32))
        view.set_dof_position_targets(targets,np.array([0],dtype=np.int32))
    initial=qs();assert max(abs(initial[n]-home[n]) for n in names if '_arm_' in n)<.02
    fixed_start=transforms()[side+'_arm_base_link'];rows=[];mimic_errors=[]
    def measure(label):
        q=qs();assert np.isfinite(list(q.values())).all();x=transforms();actual=np.linalg.inv(x[side+'_arm_base_link'])@x[side+'_arm_6_link'];expected=fk([q[side+'_arm_%d_joint'%i] for i in range(1,7)])
        pos=float(np.linalg.norm(actual[:3,3]-expected[:3,3]));angle=float(Rotation.from_matrix(expected[:3,:3].T@actual[:3,:3]).magnitude());assert pos<.0005 and angle<.002,(label,pos,angle)
        fixed=x[side+'_arm_base_link'];assert np.max(np.abs(fixed-fixed_start))<1e-5,(label,'base_pose_delta',fixed-fixed_start)
        errors=[]
        for prim in jointprims:
            for schema in prim.GetAppliedSchemas():
                if schema.startswith('PhysxMimicJointAPI:'):
                    api=PhysxSchema.PhysxMimicJointAPI(prim,schema.split(':',1)[1]);ref=stage.GetPrimAtPath(api.GetReferenceJointRel().GetTargets()[0]).GetName();errors.append(abs(q[prim.GetName()]+float(api.GetGearingAttr().Get())*q[ref]+float(api.GetOffsetAttr().Get())))
        assert len(errors)==11 and max(errors)<.005,errors;mimic_errors.extend(errors)
        gap=float(np.linalg.norm(x[side+'_gripper_left_pad_link'][:3,3]-x[side+'_gripper_right_pad_link'][:3,3]));rows.append({'label':label,'flange_error_m':pos,'flange_rotation_error_rad':angle,'pad_link_separation_m':gap,'actual_leader_rad':float(q[side+'_gripper_joint'])});return q,gap
    measure('default_open_and_play')
    arm_targets={side+'_arm_%d_joint'%i:home[side+'_arm_%d_joint'%i]+v for i,v in [(2,.08),(4,.06),(6,-.12)]}
    command(arm_targets);update(180);q,_=measure('arm_joint_motion')
    assert max(abs(q[n]-v) for n,v in arm_targets.items())<.015
    command({side+'_gripper_joint':.1});update(180);q,closed=measure('gripper_nearly_closed');assert abs(q[side+'_gripper_joint']-.1)<.01
    command({side+'_gripper_joint':.7});update(180);q,opened=measure('gripper_open');assert abs(q[side+'_gripper_joint']-.7)<.01 and opened-closed>.04,(closed,opened)
    command({n:v for n,v in home.items() if '_arm_' in n or n==side+'_gripper_joint'});update(180);measure('restored_home')
    timeline.stop();update(6);timeline.play();update(100);view,names,body=bind();measure('stop_play_restart')
    timeline.pause()
    # 始终复用Kit透视视口，不创建或初始化腕部传感器采集。
    box=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render']).ComputeWorldBound(root).ComputeAlignedBox();lo=np.asarray(box.GetMin());hi=np.asarray(box.GetMax());center=(lo+hi)/2;span=float(max(hi-lo));viewport=get_active_viewport();viewport.resolution=(1280,960);viewport.resolution_scale=1.
    camera=UsdGeom.Camera(stage.GetPrimAtPath(viewport.camera_path));camera.GetFocalLengthAttr().Set(30.);camera.GetHorizontalApertureAttr().Set(30.);camera.GetVerticalApertureAttr().Set(22.5)
    renders={}
    for label,direction in [('front',(1,-1,.45)),('side',(.1,-1.5,.3)),('rear',(-1,1,.45)),('top',(.1,-.15,1.8))]:
        eye=center+np.asarray(direction)*max(.4,span*1.15);ViewportManager.set_camera_view(str(viewport.camera_path),eye=eye.tolist(),target=center.tolist());update(30)
        dest=a.output/(label+'.png');capture=capture_viewport_to_file(viewport,str(dest));task=asyncio.ensure_future(capture.wait_for_result())
        while not task.done():app.update()
        task.result();omni.kit.renderer_capture.acquire_renderer_capture_interface().wait_async_capture();update(4)
        pixels=np.asarray(Image.open(dest).convert('RGB'));assert dest.stat().st_size>150000 and pixels.mean()>30 and pixels.std()>15
        renders[label]={'file':dest.name,'bytes':dest.stat().st_size,'mean':float(pixels.mean()),'std':float(pixels.std())}
    # 只按交付层做依赖检查，Kit临时透视相机不计入机器人相机数量。
    layers,assets,missing=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(a.file.resolve())));assert len(layers)==1 and not assets and not missing
    assert hashlib.sha256(a.file.read_bytes()).hexdigest()==original
    result={'status':'passed','file':a.file.name,'sha256':original,'side':side,'dofs':18,'native_mimic':11,'max_mimic_error_rad':float(max(mimic_errors)),'fixed_base':True,'stop_play_restart':True,'wrist_camera_count':1,'sensor_render_products_created':False,'ROS_graph':False,'physics_engine':'CPU PhysX 240Hz','motion_checks':rows,'renders':renders,'external_dependencies':0}
    (a.output/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));print('SINGLE_ARM_VALIDATION_PASSED',side,flush=True)


if __name__=='__main__':main()
