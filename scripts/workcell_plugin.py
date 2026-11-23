"""统一中文操作面板：保留已验阀门台架，另提供有通道的移动工作场景。"""
import json
import subprocess
import sys
import time
from pathlib import Path

REPO=Path(__file__).resolve().parents[1]
ROOTS=['/World/ValveStation','/World/ValveStation2','/World/ValveStation3']

def build(executor, output):
    import numpy as np
    import omni.usd
    from pxr import Usd,UsdGeom,UsdPhysics,Gf
    out=Path(output);out.mkdir(parents=True,exist_ok=True)
    stage=omni.usd.get_context().get_stage()
    if executor.world.is_playing():raise RuntimeError('先暂停并结束动作，再保存工作场景')
    native=executor.articulation._physics_view
    fields={k:np.asarray(getattr(native,m)()).copy() for k,m in {
        'q':'get_dof_positions','root':'get_root_transforms','targets':'get_dof_position_targets',
        'kp':'get_dof_stiffnesses','kd':'get_dof_dampings','force':'get_dof_max_forces'}.items()}
    paths=[str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI) and any(str(p.GetPath()).startswith(r+'/') for r in ROOTS)]
    from isaacsim.core.simulation_manager import SimulationManager
    rigid=SimulationManager.get_physics_sim_view().create_rigid_body_view(paths)
    fields['valve_poses']=np.asarray(rigid.get_transforms()).copy()
    np.savez_compressed(out/'state.npz',**fields)
    meta={'names':list(executor.articulation.dof_names),'valve_paths':list(rigid.prim_paths),
          'mimic':getattr(executor,'_mimic_map',None)}
    (out/'state.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2))
    bench=out/'bench.usdc';stage.Flatten().Export(str(bench))
    mobile=out/'mobile.usdc';stage.Flatten().Export(str(mobile));saved=Usd.Stage.Open(str(mobile))
    saved.GetPrimAtPath('/humanoid/BenchWorldFixedJoint').GetAttribute('physics:jointEnabled').Set(False)
    for prim in Usd.PrimRange(saved.GetPrimAtPath('/humanoid')):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    UsdPhysics.ArticulationRootAPI.Apply(saved.GetPrimAtPath('/humanoid/Geometry/base_link'))
    cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','proxy'],False,True)
    shifts={};layouts=[]
    def place(path,x,y):
        prim=saved.GetPrimAtPath(path);bounds=cache.ComputeWorldBound(prim).ComputeAlignedRange()
        center=np.array((bounds.GetMin()+bounds.GetMax())/2)
        delta=np.array([x-center[0],y-center[1],0.])
        UsdGeom.Xformable(prim).AddTranslateOp(opSuffix='workcell').Set(Gf.Vec3d(*delta.tolist()))
        shifts[path]=delta.tolist()
    for i,r in enumerate(ROOTS):place(r,3.,-3.+2*i)
    if saved.GetPrimAtPath('/World/PatrolCabinet'):place('/World/PatrolCabinet',3.,3.)
    for path,source,delta in [('/World/L3Station',REPO/'assets/l3_operable/station_all.usda',[2.2,6.2,0.]),
                              ('/World/OperationPanel',REPO/'assets/operation_panel.usda',[2.1,9.,0.])]:
        if not source.exists():raise FileNotFoundError(source)
        prim=UsdGeom.Xform.Define(saved,path);prim.GetPrim().GetReferences().AddReference(str(source))
        prim.AddTranslateOp(opSuffix='workcell').Set(Gf.Vec3d(*delta))
    cache.Clear()
    for path in ROOTS+['/World/PatrolCabinet','/World/L3Station','/World/OperationPanel']:
        if not saved.GetPrimAtPath(path):continue
        b=cache.ComputeWorldBound(saved.GetPrimAtPath(path)).ComputeAlignedRange()
        lo,hi=np.array(b.GetMin()),np.array(b.GetMax())
        if lo[0]<2.:raise RuntimeError('工位侵入中央通道：'+path)
        layouts.append({'path':path,'min':lo.tolist(),'max':hi.tolist()})
    saved.GetRootLayer().Save()
    manifest={'output':str(out),'bench':str(bench),'mobile':str(mobile),'shifts':shifts,'stations':layouts,
      'aisle_center_bounds':[-1.2,1.2,-4.,10.], 'minimum_station_x':min(x['min'][0]for x in layouts),
      'mode_boundary':'移动场景用于轮式行走；阀门接触仍使用已验证的固定底盘台架，未声称移动驻车已标定'}
    (out/'layout.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    return manifest

def load(executor,output,mode,manipulation_device="object_3"):
    import numpy as np
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager
    out=Path(output);data=json.loads((out/'layout.json').read_text());meta=json.loads((out/'state.json').read_text());state=np.load(out/'state.npz')
    if mode not in ('mobile','bench','cabinet','manipulation'):raise ValueError(mode)
    if mode=='cabinet':
        from workcell_cabinet import build_scene
        data['cabinet']=str(build_scene(out))
    if mode=='manipulation':
        from l3_manipulation_scene import build as build_manipulation
        data['manipulation']=str(build_manipulation(out,manipulation_device))
    collector=getattr(executor,'_human_collection_runner',None)
    if collector is not None and collector.recorder is not None:
        raise RuntimeError('采集尚未结束，请先停止或等待保存')
    owner=getattr(executor,'_l3_station',None)
    if owner is not None and (owner.queue or getattr(owner,'_robot_busy',False) or owner._approach_busy()):
        raise RuntimeError('先停止电柜操作与底盘任务，再切换场景')
    manip=getattr(executor,'_l3_manipulation',None)
    if manip is not None and (getattr(manip,'grasped',False) or getattr(manip,'recovery_required',False)):
        raise RuntimeError('新接触动作仍需松爪退出，禁止直接切场景')
    manip=getattr(executor,'_l3_manipulation',None)
    if manip and (getattr(manip,'grasped',False) or getattr(manip,'recovery_required',False)):
        raise RuntimeError('旋钮或压板仍有接触，请先松爪退出')
    current=getattr(executor,'_workcell_mode',None)
    if current:
        if executor._base_cmd is not None:raise RuntimeError('正在刹停，暂不能切换场景')
        if current=='cabinet' and getattr(getattr(executor,'_workcell_cabinet_contact',None),'pending_recovery',None):
            raise RuntimeError('动力柜仍在夹持，请先松爪退出')
        if current=='bench':
            from valve_feedback import capture
            for r in ROOTS:
                contact=capture(executor,r+'/Valve')['contacts']
                if contact.get('contact_count',0):raise RuntimeError('阀门仍有接触，先松爪退出')
    if getattr(executor,'_workcell_motion',None):raise RuntimeError('先停止行走')
    executor.world.pause()
    old=getattr(executor,'_l3_station',None)
    if old is not None and getattr(old,'window',None):old.window.visible=False
    executor.articulation=None
    # 切换 stage 后旧相机包装器指向已销毁的渲染产品，不能复用于新场景。
    executor._cameras.clear()
    executor._attached_cameras.clear()
    World.clear_instance()
    context=omni.usd.get_context();context.open_stage(data[mode])
    while context.get_stage_loading_status()[2]:executor.simulation_app.update()
    World.clear_instance()
    executor.world=World(physics_dt=1/240,rendering_dt=1/240 if mode=='bench' else 1/60,stage_units_in_meters=1.,physics_prim_path='/physicsScene',set_defaults=False)
    executor.articulation=executor.world.scene.add(Articulation('/humanoid/Geometry/base_link' if mode=='mobile' else '/humanoid',name='workcell_robot'))
    import arm_kin
    arm_kin.set_urdf(executor._config['robot']['presets']['v3_ctag2f120_rm65']['urdf_path'])
    executor.robot_prim_path='/humanoid'
    executor.world.reset();executor.world.pause();a=executor.articulation;v=a._physics_view;ids=np.array([0],np.uint32)
    q=state['q'].copy();root=state['root'].copy()
    if mode!='bench':
        transport=json.loads((REPO/'assets/l3_operable/verified_transport_pose.json').read_text())
        for side in transport['by_side'].values():
            for name,value in zip(side['joint_names'],side['goal_q']):q[0,meta['names'].index(name)]=value
        root[0,:2]=[0.,0.] if mode=='mobile' else [.12053103,-.00074378]
        root[0,3:]=[0.,0.,0.,1.]
        if mode=='cabinet':q[0,meta['names'].index('lift_joint')]=-.08
        if mode=='manipulation':
            root[0,:2]=[2.32280795,6.3394273 if manipulation_device=='object_3' else 6.1394273]
            q[0,meta['names'].index('lift_joint')]=-.16 if manipulation_device=='object_3' else -.30
        for i,n in enumerate(meta['names']):
            if n.startswith('caster_'):q[0,i]=0.
    v.set_root_transforms(root.astype(np.float32),ids);a.set_joint_positions(q);a.set_joint_velocities(np.zeros_like(q))
    a.set_joint_position_targets(q if mode!='bench' else state['targets'])
    for key,method in [('kp','set_dof_stiffnesses'),('kd','set_dof_dampings'),('force','set_dof_max_forces')]:getattr(v,method)(state[key],ids)
    if mode in ('mobile','bench'):
        rigid=SimulationManager.get_physics_sim_view().create_rigid_body_view(meta['valve_paths']);poses=state['valve_poses'].copy()
        if mode=='mobile':
            for i,path in enumerate(rigid.prim_paths):
                r=next(r for r in ROOTS if str(path).startswith(r+'/'));poses[i,:3]+=np.array(data['shifts'][r])
        ri=np.arange(rigid.count,dtype=np.uint32);rigid.set_transforms(poses,ri)
        dynamic=np.array([i for i,p in enumerate(rigid.prim_paths)if not str(p).endswith('/Mount')],np.uint32)
        rigid.set_velocities(np.zeros((rigid.count,6)),dynamic)
        kin=np.array([i for i,p in enumerate(rigid.prim_paths)if str(p).endswith('/Mount')],np.uint32)
        rigid.set_kinematic_targets(poses,kin)
    executor._mimic_map={int(k):rows for k,rows in (meta['mimic']or{}).items()};executor._mimic_targets=None
    executor._physics_view_fault=None
    executor._motion=executor._auto_pick=executor._base_cmd=None
    executor._swerve_model=executor._swerve_articulation=executor._swerve_drive_state=None
    executor._l3_station=None if hasattr(executor,'_l3_station') else None
    del executor._l3_station
    executor.set_render_interval(4 if mode=='bench' else 1)
    executor._collection_model_source=(executor.articulation,arm_kin.URDF)
    executor._collection_scene_source=(executor.articulation,data[mode])
    executor._workcell_mode=mode
    # Genie 的会话层与物理场景绑定；场景切换后不得沿用旧层/随机化记录。
    executor._genie_integration=None
    executor._simscene_attached={}
    executor._collection_simscene_randomization=None
    executor._collection_view_randomization=None
    executor._collection_view_last_record=None
    executor._manipulation_device=manipulation_device if mode=='manipulation' else None
    executor._arm_transit_safety=None
    executor._l3_manipulation=None
    if hasattr(executor,'_oxford_devices'):del executor._oxford_devices
    if mode=='cabinet':
        from workcell_cabinet import attach_probe
        attach_probe(executor,out/'cabinet_live')
        executor._defer_self_collision=True
        executor._tune_neck_drives()
        executor.world.play()
        for _ in range(120):executor.step()
        executor.world.pause()
    if mode in ('mobile','manipulation'):
        if mode=='mobile':executor.configure_swerve_base(90)
        from cabinet_inspect import CabinetProbe
        executor._cabinet_probe=CabinetProbe(executor,out/'cabinet')
        from l3_controls_runtime import attach
        from l3_station import L3Station
        runtime=attach(executor.world,context.get_stage(),REPO/'assets/l3_operable','/World/L3Station/Controls')
        station=L3Station(executor,runtime,out/'l3');station.output.mkdir(exist_ok=True);executor._l3_station=station
        if mode=='manipulation':station.selected=manipulation_device
        executor.world.add_physics_callback('l3_test_load',callback_fn=station.step)
        from oxford_device_runtime import attach_runtime
        executor._oxford_devices=attach_runtime(executor.world,context.get_stage(),'/World/OperationPanel/Devices')
        executor.world.play()
        for _ in range(120):executor.step()
        executor.world.pause()
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[-6.,-7.,7.],target=[1.5,2.,.7]) if mode=='mobile' else set_camera_view(eye=[1.05,-2.65,1.85],target=[-.2,-.95,.9])
    if mode=='manipulation':set_camera_view(eye=[.8,3.9,2.],target=[2.8,5.8,1.15])
    if mode=='cabinet':set_camera_view(eye=[-1.7,-2.4,2.1],target=[.55,0.,1.])
    executor._workcell_motion=None
    executor.world.add_physics_callback('workcell_motion',callback_fn=lambda dt:motion_step(executor,dt))
    install(executor,out)
    if mode=='manipulation':executor._l3_station.show_ui()
    return {'mode':mode,'fixed_base':bool(v.shared_metatype.fixed_base),'shapes':a.num_shapes,'finite':bool(np.isfinite(a.get_joint_positions()).all())}

def motion_step(executor,dt):
    import numpy as np
    job=getattr(executor,'_workcell_motion',None)
    if not job:return
    pose=executor._swerve_base_pose()
    attitude=executor._swerve_base_ypr()
    if not np.isfinite(np.r_[pose,attitude]).all():
        executor._workcell_motion=None;executor._base_cmd=None
        executor._physics_view_fault='行走反馈非有限，场景已暂停，需检查后显式恢复'
        executor.world.pause();return
    elapsed=float(executor.world.current_time)-job['time']
    if np.linalg.norm(pose[:2]-job['start'][:2])>=.135 or elapsed>8.:
        executor.set_base_velocity(0.,0.,vy=0.);executor._workcell_motion=None;return
    if max(abs(attitude[1:]))>np.radians(1.) or abs((pose[2]-job['start'][2]+np.pi)%(2*np.pi)-np.pi)>np.radians(2.) or max(abs(pose[0]),abs(pose[1]))>9. or not -1.0<pose[0]<1.0:
        executor.set_base_velocity(0.,0.,vy=0.);executor._workcell_motion=None;return
    executor.set_base_velocity(job['vx'],0.,vy=job['vy'])

def action(executor,output,command,index=0,angle=90.):
    import numpy as np
    out=Path(output)
    if command in ('mobile','bench','cabinet','manipulation'):return load(executor,out,command)
    if command=='human_collection':
        from human_collection_ui import run_collection
        return run_collection(executor,index)
    if command in ('view_randomize','view_restore'):
        if index.get('stop_epoch',0)!=getattr(executor,'_workcell_stop_epoch',0):
            raise InterruptedError('用户已停止，未应用预览')
        from scripts.view_randomization import apply,restore
        result=apply(executor,index,preview=True) if command=='view_randomize' else restore(executor)
        message=('已预览种子 '+str(result['seed'])+'；'+((result.get('factory_background') or {}).get('scene',{}).get('label') or '背景表面 '+str(len(result['background_materials']))+' 处')
                 if command=='view_randomize' else '已恢复预览前的外观')
        (out/'last_command.json').write_text(json.dumps({'message':message,'result':result},ensure_ascii=False))
        return result
    if command=='genie_apply':
        from scripts.genie_runtime import apply
        result=apply(executor,index)
        (out/'last_command.json').write_text(json.dumps({'message':'Genie 背景已应用：'+str(result['objects'])+' 个物体','result':result},ensure_ascii=False))
        return result
    if command=='genie_restore':
        from scripts.genie_runtime import restore
        result=restore(executor)
        (out/'last_command.json').write_text(json.dumps({'message':'已恢复原光照并隐藏 Genie 背景','result':result},ensure_ascii=False))
        return result
    if command=='manipulation_action':
        if (getattr(executor,'_workcell_mode',None)!='manipulation' or getattr(executor,'_manipulation_device',None)!=index['device']):
            load(executor,out,'manipulation',index['device'])
        return executor._l3_station.start_manipulation(index['action'],index.get('target_deg'),index['device'])
    if command=='human':
        return run_verified_human(executor,out,str(index))
    if command=='stop':
        for path in out.glob('valve_*/STOP'):path.write_text('停止')
        executor._workcell_motion=None
        owner=getattr(executor,'_l3_station',None)
        if owner is not None:owner.stop()
        if getattr(executor,'_workcell_mode','bench') in ('mobile','cabinet'):
            executor.set_base_velocity(0.,0.,vy=0.)
            for _ in range(240):
                executor.step()
                if executor._base_cmd is None:break
        executor.world.pause();return
    if command.startswith('move_'):
        if getattr(executor,'_workcell_mode','bench')!='mobile':raise RuntimeError('当前台架底盘固定，请先进入行走场景')
        if executor._workcell_motion or executor._base_cmd is not None:raise RuntimeError('正在行走或刹停，请稍候')
        owner=getattr(executor,'_l3_station',None)
        if owner is not None and (owner.queue or getattr(owner,'_robot_busy',False) or getattr(owner,'_legacy_job',None) or owner._approach_busy()):
            raise RuntimeError('电柜或手臂任务仍在执行，请先停止')
        reference=json.loads((REPO/'assets/l3_operable/verified_transport_pose.json').read_text())
        names=list(executor.articulation.dof_names);q=np.asarray(executor.articulation.get_joint_positions()).reshape(-1)
        for side in reference['by_side'].values():
            if max(abs(q[names.index(n)]-v)for n,v in zip(side['joint_names'],side['goal_q']))>.04:
                raise RuntimeError('机械臂不在运输姿态，禁止带伸出的手臂行走')
        if executor.articulation._physics_view.shared_metatype.fixed_base:raise RuntimeError('底盘仍被固定，禁止假报行走')
        vx,vy={'move_front':(.1,0.),'move_back':(-.1,0.),'move_left':(0.,.1),'move_right':(0.,-.1)}[command]
        executor._workcell_motion={'start':executor._swerve_base_pose(),'time':float(executor.world.current_time),'vx':vx,'vy':vy};executor.world.play();return
    if command=='l3':
        if not hasattr(executor,'_l3_station'):load(executor,out,'mobile')
        executor.world.play();executor._l3_station.show_ui();return
    if command=='view':
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=[-9.,-9.,8.],target=[1.5,2.8,.6]);return
    if command=='cabinet_recover':
        from workcell_cabinet import recover
        return recover(executor)
    if command=='recover':
        if getattr(executor,'_workcell_mode','bench')!='bench':raise RuntimeError('松爪退出只用于驻车验证场景')
        from workcell_valve_recovery import recover
        return recover(executor,ROOTS[index]+'/Valve',out/('recovery_'+str(time.time_ns())))
    if command=='valve':
        if getattr(executor,'_workcell_mode','bench')!='bench':raise RuntimeError('先切换阀门驻车验证场景；尚未认证移动底盘驻车操作')
        from valve_runtime import run
        from valve_feedback import capture
        stop_epoch=getattr(executor,'_workcell_stop_epoch',0)
        def check_stopped():
            if getattr(executor,'_workcell_stop_epoch',0)!=stop_epoch:
                raise InterruptedError('用户已停止，阀门动作未继续')
        if abs(executor.world.get_physics_dt()-executor.world.get_rendering_dt())>1e-9:
            raise RuntimeError('阀门逐步采样配置已改变，请重新进入驻车验证场景')
        executor.world.play()
        try:
            for _ in range(240):
                check_stopped()
                executor.step()
        finally:executor.world.pause()
        check_stopped()
        root=ROOTS[index];snap=capture(executor,root+'/Valve')
        if np.linalg.norm(np.asarray(snap['fixed_anchor']['pose']['position'])[:2]-[-.35,-1.3])>.02:
            from workcell_valve_switch import switch_station
            snap=switch_station(executor,index,out/('switch_'+str(time.time_ns())))
        check_stopped()
        requested_angle=float(angle)
        if index==2:
            limits=snap['wheel_joint']['attributes'];current=float(snap['wheel_angle_deg_wrapped'])
            angle=float(np.clip(angle,float(limits['physics:lowerLimit'])-current,float(limits['physics:upperLimit'])-current))
            if abs(angle)<3.:raise RuntimeError('已接近该方向的机械限位，请选反方向')
        directory=out/f'valve_{index+1}'/time.strftime('%Y%m%d_%H%M%S');directory.mkdir(parents=True)
        (out/f'active.json').write_text(json.dumps({'output':str(directory)}))
        executor._workcell_active_output=str(directory)
        roll=((180. if index==2 else 270.)+snap['wheel_angle_deg_wrapped'])%360.
        check_stopped()
        executor.world.play()
        try:
            result=run(executor,valve_root=root+'/Valve',output=directory,roll_deg=roll,angle=angle,
            urdf_path=executor._config['robot']['presets']['v3_ctag2f120_rm65']['urdf_path'],
            policy={'turn_joint_speed_rad_s':.8} if index else None,grasp_axial_offset_m=.006 if index==2 else 0.)
            if not result.get('success'):raise RuntimeError(result.get('error','阀门预检／执行未通过，已暂停'))
            return result
        finally:executor.world.pause()

def run_verified_human(executor, output, action_id):
    from verified_human_actions import resolve
    row=resolve(action_id);out=Path(output)
    mode=getattr(executor,'_workcell_mode',None)
    stop_epoch=getattr(executor,'_workcell_stop_epoch',0)
    state={'action_id':action_id,'title':row['title'],'status':'running','message':'正在执行：'+row['title'],
           'execution_mode':'robot_contact','scene_mode':row['mode']}
    executor._workcell_human_state=state
    executor._workcell_human_executing=True
    executor._workcell_active_output=None
    try:
        if mode!=row['mode']:
            load(executor,out,row['mode'])
        if getattr(executor,'_workcell_stop_epoch',0)!=stop_epoch:
            raise InterruptedError('用户已停止，未启动后续人形动作')
        if row['executor']=='l3_green':
            station=executor._l3_station
            if getattr(station,'_robot_busy',False) or station._approach_busy() or station.queue or station._legacy_job:
                raise RuntimeError('当前动作尚未完成，请先等待或停止')
            station.start_robot(cycles=1)
            if not station._robot_busy and station._pending_action is None:
                raise RuntimeError(station._status)
            state.update(status='submitted',message='已提交：'+row['title'])
            return state
        if row['executor'].startswith('cabinet_'):
            from workcell_cabinet import run
            directory=out/'human_actions'/action_id/time.strftime('%Y%m%d_%H%M%S')
            directory.mkdir(parents=True,exist_ok=True)
            (out/'active.json').write_text(json.dumps({'output':str(directory)}))
            executor._workcell_active_output=str(directory)
            executor.world.play()
            result=run(executor,directory,row['executor'])
        else:
            result=action(executor,out,'valve',row['index'],row['angle'])
        if not result or not result.get('pass',result.get('success',False)):
            raise RuntimeError('实际动作反馈未达标')
        state.update(status='completed',message='完成：'+row['title'])
        return result
    except Exception as error:
        state.update(status='failed',message='动作未完成：'+str(error))
        raise
    finally:
        executor._workcell_human_executing=False
        (out/'human_action_status.json').write_text(json.dumps(state,ensure_ascii=False,indent=2))


def _install_gui_menu(executor,output):
    from omni.kit.menu.utils import MenuItemDescription,add_menu_items,remove_menu_items
    old=getattr(executor,'_workcell_menu_items',None)
    if old:remove_menu_items(old,'仿真工具')
    def workcell():
        window=getattr(executor,'_workcell_window',None)
        if window is None:
            install(executor,output);window=executor._workcell_window
        window.visible=True;window.set_active(True)
    def asset_panel():
        station=getattr(executor,'_l3_station',None)
        if station is not None:
            station.show_ui()
        else:
            workcell()
            executor._workcell_collection_controls['state_label'].text='请先选择操作动作和所需场景；切换场景会重置初态与背景。'
    def vr():
        from scripts.vr_teaching_ui import open_window
        open_window(executor)
    def humanoid_batch():
        from scripts.humanoid_valve_lab_ui import open_window
        open_window(executor)
    def evaluation():
        subprocess.Popen([str(REPO/'scripts/run_power_eval.sh'),'serve','--open'],
                         cwd=str(REPO),start_new_session=True)
    items=[MenuItemDescription(name='操作与采集工作站',onclick_fn=workcell),
           MenuItemDescription(name='机构操作面板',onclick_fn=asset_panel),
           MenuItemDescription(name='VR示教与录制',onclick_fn=vr),
           MenuItemDescription(name='人形阀门批量采集',onclick_fn=humanoid_batch),
           MenuItemDescription(name='电力操作评测',onclick_fn=evaluation)]
    add_menu_items(items,'仿真工具')
    executor._workcell_menu_items=items


def install(executor,output):
    import omni.ui as ui
    import omni.kit.app
    import carb
    from verified_human_actions import actions
    out=Path(output);executor._workcell_output=out
    def launch(command,index=0,angle=90.):
        collector=getattr(executor,'_human_collection_runner',None)
        collecting=collector is not None and collector.recorder is not None
        pending=bool(getattr(executor,'_workcell_collection_pending',False))
        preview_process=getattr(executor,'_view_randomization_process',None)
        if command!='stop' and preview_process is not None and preview_process.poll() is None:
            return
        if command not in ('stop','human_collection') and (collecting or pending):
            (out/'last_command.json').write_text(json.dumps({'message':'采集尚未结束，请先停止或等待保存'},ensure_ascii=False))
            return
        if command not in ('human','human_collection','stop','genie_apply','genie_restore','view_randomize','view_restore'):executor._workcell_human_state=None
        if command=='stop':
            executor._workcell_stop_epoch=getattr(executor,'_workcell_stop_epoch',0)+1
            active_output=getattr(executor,'_workcell_active_output',None)
            if collecting or pending:
                if active_output:Path(active_output,'STOP').write_text('用户停止')
            else:
                active=out/'active.json'
                if active.exists():Path(json.loads(active.read_text())['output'],'STOP').write_text('用户停止')
            station=getattr(executor,'_l3_station',None)
            if station is not None:
                station._defer_ui(station.stop,label='统一停止当前动作')()
            # 运行中的HTTP动作按STOP/主循环队列合作停止，不再发必定409的请求。
            human_busy=getattr(executor,'_workcell_human_executing',False)
            if human_busy or (station is not None and (getattr(station,'_robot_busy',False) or station._approach_busy())):
                (out/'last_command.json').write_text(json.dumps({'message':'停止请求已提交，等待物理步响应'},ensure_ascii=False))
                return
        code=f"import sys;sys.path.insert(0,{str(REPO/'scripts')!r});from workcell_plugin import action;action(executor,{str(out)!r},{command!r},{index!r},{angle!r})"
        status_file=out/'last_command.json'
        if command=='human_collection':
            status_file=out/('collection_command_'+str(time.time_ns())+'.json')
            status_file.write_text(json.dumps({'message':'正在提交采集','running':True},ensure_ascii=False))
            executor._workcell_active_output=None
            executor._workcell_collection_previous_runner=collector
            executor._workcell_collection_pending=True
            executor._workcell_collection_command=status_file
        if command in ('view_randomize','view_restore'):
            status_file=out/('view_preview_'+str(time.time_ns())+'.json')
            status_file.write_text(json.dumps({'message':'正在设置背景与光照预览','running':True},ensure_ascii=False))
            executor._view_randomization_status=status_file
        with (out/'commands.log').open('ab') as log:
            try:
                options=index if command=='view_randomize' else (index.get('genie',{}) if command=='human_collection' else {})
                if (command in ('view_randomize','human_collection') and options.get('factory_enabled')
                        and options.get('background') and (command=='view_randomize' or options.get('enabled'))):
                    job_path=out/('factory_job_'+str(time.time_ns())+'.json')
                    job_path.write_text(json.dumps({'output':str(out),'command':command,'index':index},ensure_ascii=False))
                    args=['/usr/bin/python3',str(REPO/'scripts/factory_backgrounds.py'),'ui-job',str(job_path),str(status_file)]
                else:
                    args=['/usr/bin/python3',str(REPO/'scripts/workcell_plugin.py'),'send',code,str(status_file)]
                process=subprocess.Popen(args,stdout=log,stderr=log)
                if command=='human_collection':executor._workcell_collection_process=process
                if command in ('view_randomize','view_restore'):executor._view_randomization_process=process
            except Exception:
                if command=='human_collection':executor._workcell_collection_pending=False
                raise
        return process
    executor._workcell_launch=launch
    previous_subscription=getattr(executor,'_workcell_status_subscription',None)
    if previous_subscription is not None:
        # 先释放旧状态回调，避免新旧窗口并行更新。
        previous_subscription.unsubscribe()
        executor._workcell_status_subscription=None
    old=getattr(executor,'_workcell_window',None)
    if old:old.destroy()
    window=ui.Window('机器人与电柜／阀门工作站',width=500,height=860)
    window.position_x=max(20,float(carb.settings.get_settings().get('/app/window/width') or 1440)-510)
    window.position_y=40
    window.frame.style={'font_size':16,'Button':{'font_size':14}}
    mode={'mobile':'行走工作场景','cabinet':'固定底盘动力柜验证','manipulation':'旋钮／压板接触台架验证','bench':'固定底盘阀门验证'}.get(getattr(executor,'_workcell_mode',None),'未选择')
    widgets={}
    action_rows=actions()
    saved=getattr(executor,'_workcell_collection_ui',{})
    saved_id=saved.get('action_id','valve_1_positive')
    selected_index=next((i for i,row in enumerate(action_rows) if row['id']==saved_id),0)
    with window.frame:
        with ui.VStack(spacing=5):
            ui.Label('当前模式：'+mode,height=26)
            ui.Button('VR 双手示教（手臂／夹爪）',height=32,
                clicked_fn=lambda:__import__('scripts.vr_teaching_ui',fromlist=['open_window']).open_window(executor))
            ui.Label('人形操作与数据采集',height=28)
            ui.Label('先选动作：可仅执行看效果，也可开始采集并保存数据。',word_wrap=True,height=40)
            with ui.HStack(height=32):
                ui.Label('操作动作',width=90)
                collection_select=ui.ComboBox(selected_index,*[row['title'] for row in action_rows])
            action_preview=ui.Button('仅执行所选动作（不录制）',height=34,
                clicked_fn=lambda:execute_selected_action())
            collection_scene=ui.Label('',height=40,word_wrap=True)
            with ui.HStack(height=30):
                collection_rgb=ui.CheckBox(width=24)
                collection_rgb.model.set_value(bool(saved.get('rgb',False)))
                ui.Label('录制所选采集相机画面')
            from scripts.genie_ui import open_window as open_genie_window
            from scripts.collection_randomization_ui import build as build_randomization
            randomization=build_randomization(executor,ui,submit=launch)
            with ui.HStack(height=32):
                background_prepare=ui.Button('Genie／SimScene 资产库（高级，可选）',clicked_fn=lambda:open_genie_window(executor))
            with ui.HStack(height=30):
                ui.Label('输出目录',width=90)
                collection_output=ui.StringField()
                collection_output.model.set_value(saved.get('output_root',str(REPO/'outputs/human_data_collection/source_v5')))
            def selected_action():
                i=collection_select.model.get_item_value_model().get_value_as_int()
                if not 0<=i<len(action_rows):
                    collection_state.text='请选择操作动作'
                    return None
                return action_rows[i]
            def execute_selected_action():
                row=selected_action()
                if row is None:return
                # 单独看动作不读取输出目录和随机化参数，也不因模式不符隐式重置背景。
                if getattr(executor,'_workcell_mode',None)!=row['mode']:
                    collection_state.text='请先切换至所需场景；切换会重置场景与背景。'
                    return
                process=launch('human',row['id'])
                if process is not None:
                    collection_state.text='已提交动作（不录制）：'+row['title']
            def collection_config():
                row=selected_action()
                if row is None:return None
                path=collection_output.model.get_value_as_string().strip()
                if not path:
                    collection_state.text='请选择输出目录'
                    return None
                result={'action_id':row['id'],
                        'rgb':collection_rgb.model.get_value_as_bool(),
                        'output_root':path,
                        'stop_epoch':getattr(executor,'_workcell_stop_epoch',0)}
                try:result['genie']=randomization['snapshot']()
                except ValueError as error:
                    collection_state.text=str(error)
                    return None
                executor._workcell_collection_ui=result.copy()
                return result
            def prepare_collection_scene():
                config=collection_config()
                if config is None:return
                row=next(row for row in action_rows if row['id']==config['action_id'])
                launch(row['mode'])
            def start_collection():
                config=collection_config()
                if config is None:return
                row=next(row for row in action_rows if row['id']==config['action_id'])
                if getattr(executor,'_workcell_mode',None)!=row['mode']:
                    collection_state.text='请先切换至所需场景；切换会重置场景。'
                    return
                if getattr(executor,'_workcell_collection_pending',False):return
                runner=getattr(executor,'_human_collection_runner',None)
                if runner is not None and runner.recorder is not None:return
                executor._workcell_collection_export_message=None
                process=launch('human_collection',config)
                if process is not None:
                    from scripts.collection_randomization import advance_seed,settings
                    advance_seed(executor,config['genie'])
                    randomization['next_seed'](settings(executor)['seed'])
            def stop_collection():
                runner=getattr(executor,'_human_collection_runner',None)
                if (runner is not None and runner.recorder is not None) or getattr(executor,'_workcell_collection_pending',False):
                    launch('stop')
                    collection_state.text='已请求停止，等待动作退出并保存'
            def collection_episode():
                runner=getattr(executor,'_human_collection_runner',None)
                state=runner.status() if runner is not None else {}
                path=state.get('episode_dir')
                return Path(path) if path else None
            def open_collection_folder():
                selected=collection_output.model.get_value_as_string().strip()
                path=collection_episode() or (Path(selected).expanduser() if selected else None)
                if path is None:
                    collection_state.text='请选择输出目录'
                    return
                if not path.is_dir():
                    collection_state.text='目录尚未生成，请先采集一次'
                    return
                try:subprocess.Popen(['xdg-open',str(path)],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
                except OSError as error:collection_state.text='无法打开目录：'+str(error)
            def export_collection_hdf5():
                runner=getattr(executor,'_human_collection_runner',None)
                state=runner.status() if runner is not None else {}
                if not state.get('episode_path'):
                    collection_state.text='请先完成一次轨迹封存'
                    return
                path=Path(state['episode_path'])
                target=Path(state['episode_dir'])/'exports'/state['episode_id']
                process=getattr(executor,'_workcell_collection_export_process',None)
                if process is not None and process.poll() is None:return
                try:
                    with (Path(state['episode_dir'])/'hdf5_export.log').open('ab') as log:
                        process=subprocess.Popen([sys.executable,str(REPO/'scripts/export_human_hdf5.py'),
                                                  str(path),str(target)],stdout=log,stderr=log)
                    executor._workcell_collection_export_process=process
                    executor._workcell_collection_export_path=str(target)
                    executor._workcell_collection_export_message='正在导出 HDF5'
                except OSError as error:
                    executor._workcell_collection_export_message='导出未启动：'+str(error)
            with ui.HStack(height=34):
                collection_prepare=ui.Button('切换所需场景（重置）',clicked_fn=prepare_collection_scene)
                collection_start=ui.Button('开始采集',clicked_fn=start_collection)
                collection_stop=ui.Button('停止采集',clicked_fn=stop_collection)
            with ui.HStack(height=32):
                collection_open=ui.Button('打开数据目录',clicked_fn=open_collection_folder)
                collection_export=ui.Button('导出轨迹及视频',clicked_fn=export_collection_hdf5)
            collection_state=ui.Label('未开始采集',height=50,word_wrap=True)
            collection_path=ui.Label('',height=45,word_wrap=True)
            ui.Label('画面会先预热并短暂推进物理；曝光时间与状态尚未同步验收。',height=36,word_wrap=True)
            ui.Separator(height=8)
            with ui.ScrollingFrame(height=ui.Fraction(1)):
                with ui.VStack(spacing=5,height=0):
                    ui.Label('已验证的人形真实接触动作',height=28)
                    ui.Label('点击动作可切换对应验证场景；切换会恢复该场景初态。',word_wrap=True,height=40)
                    for row in actions():
                        widgets[row['id']]=ui.Button(row['title'],height=32,
                            clicked_fn=lambda key=row['id']:launch('human',key))
                    ui.Label('动力柜和阀门使用固定台架；旋钮1为自由轴±30°往返。',word_wrap=True,height=40)
                    ui.Label('阀门3保留0～90°限位，接近端点请选反方向。',height=26)
                    ui.Separator(height=8)
                    ui.Button('新增：旋钮／压板人形接触（台架）',height=34,clicked_fn=lambda:launch('manipulation'))
                    ui.Label('新流程：抓下把手拧旋钮；压板先松螺母再拨动。',height=26)
                    ui.Button('按钮／旋钮／压板：机构直接操作面板',height=34,clicked_fn=lambda:launch('l3'))
                    ui.Label('其余机构继续使用原来的直接操作方式。',height=26)
                    ui.Button('动力柜：松爪退出（停止夹持后使用）',height=32,clicked_fn=lambda:launch('cabinet_recover'))
                    for i in range(3):
                        ui.Button(f'阀门{i+1}：松爪退出',height=30,clicked_fn=lambda j=i:launch('recover',j))
                    with ui.CollapsableFrame('场景与行走',collapsed=True):
                        with ui.VStack(spacing=4):
                            for label,command in [('行走场景（重置）','mobile'),('动力柜台架（重置）','cabinet'),('阀门台架（重置）','bench'),('旋钮压板台架（重置）','manipulation')]:
                                ui.Button(label,height=30,clicked_fn=lambda c=command:launch(c))
                            with ui.HStack(height=32):
                                for label,key in [('前进','front'),('后退','back'),('左移','left'),('右移','right')]:
                                    ui.Button(label,clicked_fn=lambda k=key:launch('move_'+k))
                            ui.Button('查看工位总览',height=30,clicked_fn=lambda:launch('view'))
            executor._workcell_stop_button=ui.Button('停止当前动作',height=40,clicked_fn=lambda:launch('stop'))
            status=ui.Label('就绪：请选择已验证动作或机构面板',height=60,word_wrap=True)
    executor._workcell_window=window;executor._workcell_human_widgets=widgets
    executor._workcell_collection_controls={'selector':collection_select,'rgb':collection_rgb,
        'execute':action_preview,
        'output':collection_output,'prepare':collection_prepare,'start':collection_start,'stop':collection_stop,
        'open':collection_open,'export':collection_export,
        'randomization':randomization,'background_prepare':background_prepare,
        'scene_label':collection_scene,'state_label':collection_state,'path_label':collection_path}
    _install_gui_menu(executor,str(out))
    def update(event):
        from human_collection_ui import collection_view,MODE_LABELS
        path=out/'last_command.json'
        if path.exists():
            try:status.text=json.loads(path.read_text()).get('message','命令已提交')
            except (OSError,ValueError):pass
        station=getattr(executor,'_l3_station',None)
        command_path=getattr(executor,'_workcell_collection_command',None)
        command_status={}
        if command_path is not None:
            try:command_status=json.loads(command_path.read_text())
            except (OSError,ValueError):pass
            if command_status.get('running') is False:executor._workcell_collection_pending=False
            process=getattr(executor,'_workcell_collection_process',None)
            if (getattr(executor,'_workcell_collection_pending',False) and process is not None
                    and process.poll() is not None and command_status.get('running') is not False):
                executor._workcell_collection_pending=False
                command_status={'message':'采集请求进程已退出，请检查当前采集状态'}
        runner=getattr(executor,'_human_collection_runner',None)
        previous=getattr(executor,'_workcell_collection_previous_runner',None)
        view=(collection_view(executor) if command_path is None or runner is not previous
              else {'text':'未开始采集','episode_dir':'','busy':False})
        pending=bool(getattr(executor,'_workcell_collection_pending',False))
        collecting=view['busy'] or pending
        busy=(collecting or getattr(executor,'_workcell_human_executing',False) or executor._base_cmd is not None
              or (station is not None and (getattr(station,'_robot_busy',False) or station._approach_busy())))
        preview_process=getattr(executor,'_view_randomization_process',None)
        busy=busy or (preview_process is not None and preview_process.poll() is None)
        randomization['update'](busy)
        background_prepare.enabled=not busy
        for widget in widgets.values():widget.enabled=not busy
        for widget in (collection_select,action_preview,collection_rgb,collection_output,collection_prepare,collection_start):
            widget.enabled=not busy
        collection_stop.enabled=collecting
        process=getattr(executor,'_workcell_collection_export_process',None)
        if process is not None:
            code=process.poll()
            if code is not None:
                executor._workcell_collection_export_process=None
                executor._workcell_collection_export_message=(
                    'HDF5 已保存：'+executor._workcell_collection_export_path if code==0
                    else 'HDF5 导出失败，请检查回合目录中的 hdf5_export.log')
        collection_export.enabled=not collecting and bool(view['episode_dir']) and process is None
        i=collection_select.model.get_item_value_model().get_value_as_int()
        if 0<=i<len(action_rows):
            required=action_rows[i]['mode']
            actual=getattr(executor,'_workcell_mode',None)
            collection_scene.text='所需：'+MODE_LABELS[required]+'；当前：'+MODE_LABELS.get(actual,'未选择')
            collection_start.enabled=not busy and actual==required
        if view['busy'] or view['text']!='未开始采集':collection_state.text=view['text']
        elif command_status.get('message'):collection_state.text=command_status['message']
        collection_path.text=('数据位置：'+view['episode_dir']) if view['episode_dir'] else ''
        export_message=getattr(executor,'_workcell_collection_export_message',None)
        if export_message:collection_path.text+='\n'+export_message
        human=getattr(executor,'_workcell_human_state',None)
        if human:
            if human['status']=='submitted':
                station=getattr(executor,'_l3_station',None)
                if station is not None:
                    human['message']=station._status
                    if not station._robot_busy and not station._approach_busy():
                        human['status']='completed' if station._status.startswith('完成：') else 'failed'
                        (out/'human_action_status.json').write_text(json.dumps(human,ensure_ascii=False,indent=2))
            status.text=human['message']
            if not collecting:collection_state.text='仅执行动作（不录制）：'+human['message']
    executor._workcell_status_subscription=omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(update,name='工作站状态')

if __name__=='__main__':
    from valve_operation import remote
    if len(sys.argv)>1 and sys.argv[1]=='send':
        status_path=Path(sys.argv[3])
        status_path.write_text(json.dumps({'message':'命令正在执行，请稍候','running':True},ensure_ascii=False))
        try:
            import os
            remote(sys.argv[2],url='http://127.0.0.1:'+os.environ.get('ROUTE_MANAGER_PORT','18765'),timeout=1200)
            message='命令已提交，请查看动作反馈'
            ok=True
        except Exception as error:
            message='动作未完成：'+str(error)
            ok=False
        status_path.write_text(json.dumps({'message':message,'running':False,'ok':ok},ensure_ascii=False))
    else:
        import argparse
        parser=argparse.ArgumentParser(description=__doc__)
        parser.add_argument('command',choices=['install','mobile','bench','cabinet','manipulation','stop'])
        parser.add_argument('--output',type=Path,default=REPO/'outputs/unified_workcell_20261103')
        args=parser.parse_args()
        code=f"import sys;sys.path.insert(0,{str(REPO/'scripts')!r});from workcell_plugin import install,action;"
        code+=(f"install(executor,{str(args.output)!r})" if args.command=='install' else
               f"action(executor,{str(args.output)!r},{args.command!r})")
        print(remote(code,timeout=600))
