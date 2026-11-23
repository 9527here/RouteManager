#!/usr/bin/env python3
"""Lab共享物理时钟下的多人形真实接触阀门采集；复用已验反馈执行器。"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from types import SimpleNamespace
import time

REPO=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(REPO))
sys.path.insert(0,str(REPO/'outputs/dependencies/humanoid_valve_py312'))


def write(path,data):
    pending=Path(path).with_suffix('.tmp')
    pending.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False))
    pending.replace(path)


def setup(args,sim,scene,metadata,output):
    import numpy as np
    import omni.physics.tensors as tensors
    from pxr import UsdPhysics
    from humanoid_valve_lab_adapter import LabValveExecutor,NativePhysicsInterface
    config=json.loads((REPO/'config.json').read_text())
    reference=metadata['snapshot']
    saved=np.load(REPO/'outputs/unified_workcell_20261103/state.npz')
    saved_meta=json.loads((REPO/'outputs/unified_workcell_20261103/state.json').read_text())
    parameters=json.loads((REPO/'assets/humanoid_valve_lab/runtime_parameters.json').read_text())
    origins=scene.env_origins.cpu().numpy()
    for i,origin in enumerate(origins):
        joint=UsdPhysics.Joint(sim.stage.GetPrimAtPath(f'/World/envs/env_{i}/Workcell/Robot/BenchWorldFixedJoint'))
        from pxr import Gf
        joint.GetLocalPos0Attr().Set(Gf.Vec3f(*(np.array(reference['base_pose']['position'])+origin)))
    from pxr import Usd,UsdPhysics
    write(output/'stage_roots.json',{'articulation_roots':[str(p.GetPath()) for p in sim.stage.Traverse()
        if p.HasAPI(UsdPhysics.ArticulationRootAPI)]})
    sim.reset()
    from pxr import UsdUtils
    gpu=args.device.startswith('cuda')
    simulation_view=tensors.create_simulation_view('torch' if gpu else 'numpy',stage_id=UsdUtils.StageCache.Get().GetId(sim.stage).ToLongInt())
    if gpu:
        from humanoid_valve_gpu_views import HostSimulationView
        simulation_view=HostSimulationView(simulation_view)
    simulation_view.set_subspace_roots('/')
    executors=[]
    for i,origin in enumerate(origins):
        root=f'/World/envs/env_{i}/Workcell/Robot'
        native=simulation_view.create_articulation_view(root+'/BenchWorldFixedJoint')
        if native.count!=1:raise RuntimeError(f'环境{i}机器人数量异常：{native.count}')
        names=list(native.shared_metatype.dof_names)
        if set(names)!=set(reference['state']['joint_names']) or native.max_shapes!=96:
            raise RuntimeError('机器人身份/50DOF/96碰撞体不符，禁止继续')
        idx=np.array([0],np.uint32)
        order=[reference['state']['joint_names'].index(n) for n in names]
        q=np.array(reference['state']['positions'],np.float32)[order].reshape(1,-1)
        targets=np.array(reference['state']['cmd_positions'],np.float32)[order].reshape(1,-1)
        pose=reference['base_pose'];quat=pose['orientation']
        root_pose=np.array([[*(np.array(pose['position'])+origin),*quat[1:],quat[0]]],np.float32)
        native.set_root_transforms(root_pose,idx)
        native.set_dof_positions(q,idx)
        native.set_dof_velocities(np.zeros_like(q),idx)
        native.set_dof_position_targets(targets,idx)
        native.set_dof_velocity_targets(np.zeros_like(q),idx)
        source_order=[saved_meta['names'].index(n) for n in names]
        for key,method in [('kp','set_dof_stiffnesses'),('kd','set_dof_dampings'),('force','set_dof_max_forces')]:
            getattr(native,method)(saved[key][:,source_order].copy(),idx)
        parameter_order=[parameters['dof_names'].index(n) for n in names]
        caps=np.array(parameters['values']['get_dof_max_velocities'],np.float32)[:,parameter_order]
        native.set_dof_max_velocities(caps,idx)
        mimic={names.index(saved_meta['names'][int(leader)]):[(names.index(saved_meta['names'][int(follower)]),ratio)
            for follower,ratio in rows] for leader,rows in saved_meta['mimic'].items()}
        executor=LabValveExecutor(sim,simulation_view,native,root,config,mimic)
        executor.env_id=i
        executor.valve_root=f'/World/envs/env_{i}/Workcell/ValveStation/Valve'
        executors.append(executor)
        prefix=f'/World/envs/env_{i}/Workcell/ValveStation'
        paths=[prefix+'/Mount',prefix+'/Valve/base_link',prefix+'/Valve/wheel_link']
        rigid=simulation_view.create_rigid_body_view(paths)
        poses=[]
        from scipy.spatial.transform import Rotation
        for path in rigid.prim_paths:
            suffix=str(path).removeprefix(prefix)
            original='/World/ValveStation'+suffix
            if suffix=='/Mount':
                p=reference['fixed_anchor']['pose'];rotation=p['orientation']
                poses.append([*(np.array(p['position'])+origin),*rotation[1:],rotation[0]])
            else:
                matrix=np.array(metadata['rigid_poses'][original]);rotation=Rotation.from_matrix(matrix[:3,:3]).as_quat()
                poses.append([*(matrix[:3,3]+origin),*rotation])
        poses=np.array(poses,np.float32);ids=np.arange(rigid.count,dtype=np.uint32)
        rigid.set_transforms(poses,ids)
        dynamic=np.array([j for j,p in enumerate(rigid.prim_paths) if not str(p).endswith('/Mount')],np.uint32)
        rigid.set_velocities(np.zeros((rigid.count,6),np.float32),dynamic)
        kin=np.array([j for j,p in enumerate(rigid.prim_paths) if str(p).endswith('/Mount')],np.uint32)
        # GPU张量后端没有kinematic target setter；本固定夹具只在reset时恢复pose。
        if not gpu:rigid.set_kinematic_targets(poses,kin)
    for _ in range(120):
        for executor in executors:executor._apply_software_mimic()
        sim.step(render=False);scene.update(sim.get_physics_dt())
    rigid_paths=[str(p.GetPath()) for p in sim.stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    interface=NativePhysicsInterface(sim,simulation_view,rigid_paths)
    from humanoid_valve_lab_scope import BatchIsolation
    isolation=BatchIsolation(sim,interface,origins,scene.cfg.env_spacing)
    sim._humanoid_isolation=isolation
    policy_text=(REPO/'assets/robot_safety/policy.json').read_text()
    for executor in executors:
        executor._physics_interface=interface
        executor._lab_environment_scope=isolation.scopes[executor.env_id]
        executor._feedback_cache_by_tick=True
        policy_file=output/f'policy_env_{executor.env_id}.json'
        policy_file.write_text(policy_text.replace('/humanoid',executor.robot_prim_path))
        executor._valve_safety_policy_path=policy_file
    if gpu:
        from humanoid_valve_gpu_views import TensorContacts
        contacts=TensorContacts(sim,simulation_view.native,executors)
        sim._gpu_contacts=contacts
        for i,executor in enumerate(executors):executor._contact_reader=lambda i=i:contacts.read_cpu(i)
    from valve_feedback import capture
    reports=[]
    for i,executor in enumerate(executors):
        snapshot=capture(executor,executor.valve_root)
        write(output/f'initial_env_{i}.json',snapshot)
        expected=np.array(reference['base_pose']['position'])+origins[i]
        error=float(np.linalg.norm(np.array(snapshot['base_pose']['position'])-expected))
        reports.append({'env_id':i,'root_error_m':error,'fixed_base':snapshot['robot_native_fixed_base'],
            'shapes':executor.articulation.num_shapes,'contacts_available':snapshot['contacts']['available'],
            'wheel_drive_schemas':snapshot['wheel_joint']['drive_schemas']})
    report={'pass':all(r['root_error_m']<.001 and r['fixed_base'] and r['shapes']==96 and r['contacts_available']
        and not r['wheel_drive_schemas'] for r in reports),'environments':reports}
    write(output/'clone_validation.json',report)
    if not report['pass']:raise RuntimeError('克隆初态/驻车/接触报告/被动轴检查未通过')
    return executors,origins


def run(args,sim,scene,executors,metadata,output,preview_camera):
    from greenlet import greenlet
    from valve_runtime import run as run_valve
    from humanoid_valve_lab_recorder import HumanoidValveRecorder,PHASES
    recorder=HumanoidValveRecorder(args,sim,scene,executors,preview_camera,output,metadata)
    recorder.update_images(force=True)
    workers=[]
    for i,executor in enumerate(executors):
        directory=output/f'env_{i}'
        directory.mkdir()
        workers.append(greenlet(lambda e=executor,d=directory:run_valve(e,valve_root=e.valve_root,
            output=d,roll_deg=metadata['roll_deg'],angle=90.,
            urdf_path=e._config['robot']['presets']['v3_ctag2f120_rm65']['urdf_path'],
            allow_invariant_assembly=True)))
    results=[None]*len(workers)
    started=time.monotonic();next_progress=0.
    failed=False
    try:
        while not all(worker.dead for worker in workers):
            if (output/'STOP').exists() or failed:
                for i in range(len(workers)):(output/f'env_{i}/STOP').touch()
            for i,worker in enumerate(workers):
                if not worker.dead:
                    result=worker.switch()
                    if worker.dead:
                        results[i]=result
                        failed|=not bool(result and result.get('success'))
            now=time.monotonic()
            if now>=next_progress:
                message='；'.join(f'环境{i+1}：'+('完成' if workers[i].dead and results[i].get('success') else
                    results[i].get('error','未完成') if workers[i].dead else PHASES.get(e.phase_sink.phase,e.phase_sink.phase))
                    for i,e in enumerate(executors))
                write(output/'progress.json',{'status':'running','message':message,'total_episodes':len(workers),
                    'completed_episodes':sum(w.dead for w in workers),'successful_episodes':sum(bool(r and r.get('success'))for r in results),
                    'num_envs':len(workers),'elapsed_seconds':now-started})
                next_progress=now+.5
            if all(worker.dead for worker in workers):break
            recorder.before_step([not worker.dead for worker in workers])
            for executor in executors:executor._apply_software_mimic()
            sim.step(render=False);scene.update(sim.get_physics_dt())
            sim._humanoid_isolation.check()
            recorder.after_step()
        status='cancelled' if (output/'STOP').exists() else 'failed' if failed else 'completed'
        recorder.update_images(force=True)
        recorder.close(results,status)
    except BaseException as error:
        for i in range(len(workers)):(output/f'env_{i}/STOP').touch()
        recorder.abort(error)
        raise
    summary={'status':status,'results':results,'all_success':all(r and r.get('success') for r in results),
        'total_episodes':len(workers),'completed_episodes':sum(w.dead for w in workers),
        'successful_episodes':sum(bool(r and r.get('success'))for r in results),'num_envs':len(workers),
        'elapsed_seconds':time.monotonic()-started,'message':'人形真实接触阀门采集已结束，逐环境结果已保存'}
    write(output/'summary.json',summary)
    write(output/'isolation_validation.json',sim._humanoid_isolation.report())
    write(output/'progress.json',{k:v for k,v in summary.items() if k!='results'})
    return results


def main():
    launch_started=time.monotonic();timings={}
    from isaaclab.app import add_launcher_args,launch_simulation
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--num-envs',type=int,default=4)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--preview',action='store_true')
    parser.add_argument('--rgb',action='store_true')
    parser.add_argument('--episodes',type=int,default=1)
    parser.add_argument('--seed',type=int,default=20261110)
    parser.add_argument('--randomize-visuals',action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument('--probe-only',action='store_true')
    parser.add_argument('--render-probe',action='store_true')
    parser.add_argument('--controller',choices=('cpu','gpu'),default='cpu')
    add_launcher_args(parser);parser.set_defaults(device='cpu');args=parser.parse_args()
    if args.render_probe:args.preview=True
    if not 1<=args.num_envs<=4 or args.episodes!=1:parser.error('首版支持1～4个环境、每环境1回合')
    if args.device!='cpu' and not args.device.startswith('cuda'):parser.error('支持cpu或cuda:N')
    if args.device.startswith('cuda') and args.controller!='gpu' and not args.probe_only:parser.error('CUDA物理请同时使用--controller gpu')
    if args.controller=='gpu' and not args.device.startswith('cuda'):parser.error('GPU控制须同时使用--device cuda:N')
    if not 0<=args.seed<2**32:parser.error('种子须为0～4294967295的整数')
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
    if (output/'asset.json').exists() or (output/'summary.json').exists():raise RuntimeError('请为每批使用新目录')
    signal.signal(signal.SIGTERM,lambda *_:(output/'STOP').touch())
    write(output/'progress.json',{'status':'running','message':'正在准备已验证的人形阀门工位'})
    command=[os.environ.get('SIMSCENE_PYTHON','/home/jy/simscene/.controller-venv/bin/python'),
        str(REPO/'scripts/humanoid_valve_lab_assets.py'),str(output/'assets'),
        '--num-envs',str(args.num_envs),'--seed',str(args.seed)]
    if args.randomize_visuals:command.append('--randomize-visuals')
    subprocess.run(command,check=True)
    timings['asset_prepare_seconds']=time.monotonic()-launch_started
    metadata=json.loads((output/'assets/asset.json').read_text())
    if (output/'STOP').exists():
        write(output/'progress.json',{'status':'cancelled','total_episodes':args.num_envs,'completed_episodes':0,
            'message':'准备期间已停止，未启动机器人动作'})
        return 0
    import isaaclab.sim as sim_utils
    from isaaclab.assets import ArticulationCfg,AssetBaseCfg,RigidObjectCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.scene import InteractiveSceneCfg
    from isaaclab.sensors import CameraCfg,ContactSensorCfg
    from isaaclab.sim import SimulationContext
    from isaaclab.utils import instantiate
    from isaaclab_physx.physics import PhysxCfg
    cfg=InteractiveSceneCfg(num_envs=args.num_envs,env_spacing=16.,replicate_physics=False)
    cfg.ground=AssetBaseCfg(prim_path='/World/ground_plane',spawn=sim_utils.GroundPlaneCfg(
        usd_path=str(REPO/'assets/humanoid_valve_lab/ground.usda'),
        physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=1.,dynamic_friction=1.,restitution=0.)))
    cfg.light=AssetBaseCfg(prim_path='/World/Light',spawn=sim_utils.DomeLightCfg(intensity=150. if args.randomize_visuals else 450.))
    cfg.workcell=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/Workcell',spawn=sim_utils.UsdFileCfg(usd_path=metadata['asset']))
    # 轮盘是唯一sensor，机器人身体只做filter；无需给全部61连杆启用CPU接触事件。
    # 源资产已给轮盘和双指垫配置ContactReportAPI。
    state=metadata['snapshot']['state'];pose=metadata['snapshot']['base_pose'];q=pose['orientation']
    cfg.robot=ArticulationCfg(prim_path='{ENV_REGEX_NS}/Workcell/Robot',spawn=None,
        articulation_root_prim_path='/BenchWorldFixedJoint',
        init_state=ArticulationCfg.InitialStateCfg(pos=tuple(pose['position']),rot=tuple(q[1:]+q[:1]),
            joint_pos=dict(zip(state['joint_names'],state['positions']))),
        actuators={'preserved':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=None,damping=None)})
    for name,path in [('wheel','Valve/wheel_link'),('base','Valve/base_link'),('mount','Mount')]:
        setattr(cfg,name,RigidObjectCfg(prim_path='{ENV_REGEX_NS}/Workcell/ValveStation/'+path,spawn=None))
    # Lab默认关闭contact processing；声明真实传感器才能保留已验逐物理步接触事件。
    cfg.wheel_contact=ContactSensorCfg(prim_path='{ENV_REGEX_NS}/Workcell/ValveStation/Valve/wheel_link',
        update_period=0.,history_length=1,max_contact_data_count_per_prim=128)
    sim_cfg=sim_utils.SimulationCfg(device=args.device,dt=1/240,render_interval=8,
        physics=PhysxCfg(solver_type=1,enable_ccd=args.device=='cpu',enable_stabilization=False),use_newton_actuators=False)
    launch_cfg=SimpleNamespace(sim=sim_cfg,scene=cfg,preview=CameraCfg(prim_path='/World/LivePreview') if args.preview or args.rgb else None)
    try:
        with launch_simulation(launch_cfg,args):
            try:
                sim=SimulationContext(sim_cfg)
                import omni.kit.app
                for _ in range(6):omni.kit.app.get_app().update()
                scene=instantiate(cfg)
                if args.randomize_visuals:
                    from humanoid_valve_lab_visuals import attach
                    metadata['visuals']=attach(sim.stage,scene.env_origins.cpu().numpy(),metadata['visuals'])
                    write(output/'visual_randomization.json',metadata['visuals'])
                executors,origins=setup(args,sim,scene,metadata,output)
                camera=None
                if args.preview or args.rgb:
                    from l3_live_preview import PreviewCameras
                    from humanoid_valve_render import NativeVisualPoseBridge
                    bridge=NativeVisualPoseBridge(sim,executors)
                    camera=PreviewCameras(sim.stage,origins,eye_offset=(1.05,-2.65,1.85),
                        target_offset=(-.2,-.95,.9),far_clip=12. if args.randomize_visuals else 5.,pose_bridge=bridge,tiled=True)
                    for _ in range(8):sim.render();camera.read_rgb()
                sim._humanoid_isolation.arm_guard()
                if args.probe_only:
                    if args.device.startswith('cuda'):
                        view=sim._gpu_contacts.view;impulses,counts,penetration=sim._gpu_contacts.gpu()
                        write(output/'gpu_probe.json',{'device':str(impulses.device),'contacts_shape':list(impulses.shape),
                            'robot_counts':[e.articulation.num_shapes for e in executors],
                            'enable_gpu_dynamics':sim.stage.GetPrimAtPath(sim_cfg.physics_prim_path).GetAttribute('physxScene:enableGPUDynamics').Get(),
                            'broadphase':sim.stage.GetPrimAtPath(sim_cfg.physics_prim_path).GetAttribute('physxScene:broadphaseType').Get(),
                            'ccd':False})
                    write(output/'progress.json',{'status':'completed','message':'4环境人形/被动阀门初态探测通过'})
                    return 0
                if args.render_probe:
                    import numpy as np
                    import usdrt
                    from pxr import UsdUtils
                    from PIL import Image
                    rt=usdrt.Usd.Stage.Attach(UsdUtils.StageCache.Get().GetId(sim.stage).ToLongInt())
                    observations=[]
                    for label in ('initial','grasp'):
                        if label=='grasp':
                            q=executors[0].articulation.get_joint_positions()
                            plan=json.loads((Path(metadata['reference'])/'plan.json').read_text())
                            for name,value in zip(plan['joint_names'],plan['stages']['descent'][-1]['q']):
                                q[0,executors[0].articulation.dof_names.index(name)]=value
                            view=executors[0].articulation._physics_view;ids=np.array([0],np.uint32)
                            view.set_dof_positions(q.astype(np.float32),ids);view.set_dof_position_targets(q.astype(np.float32),ids)
                            view.set_dof_velocities(np.zeros_like(q,dtype=np.float32),ids)
                            sim.step(render=False);scene.update(sim.get_physics_dt())
                        for _ in range(3):sim.render();pixels=camera.read_rgb()
                        Image.fromarray(pixels[0]).save(output/(label+'.png'))
                        e=executors[0];paths=e.articulation._physics_view.link_paths[0]
                        path=next(str(p)for p in paths if str(p).endswith('/right_gripper_left_pad_link'))
                        prim=rt.GetPrimAtPath(path)
                        observations.append({'label':label,'native_position':e._link_pose_table()['right_gripper_left_pad_link'][0].tolist(),
                            'render_attributes':{a.GetName():str(a.Get()) for a in prim.GetAttributes() if 'omni' in a.GetName()}})
                    write(output/'render_probe.json',{'diagnostic_direct_state_set':True,'observations':observations})
                    write(output/'progress.json',{'status':'completed','message':'仅图像同步诊断，不是接触示教数据'})
                    return 0
                timings['startup_clone_warmup_seconds']=time.monotonic()-launch_started-timings['asset_prepare_seconds']
                began=time.monotonic()
                if args.controller=='gpu':
                    from humanoid_valve_gpu_runtime import run_gpu
                    results=run_gpu(args,sim,scene,executors,metadata,output,camera)
                else:results=run(args,sim,scene,executors,metadata,output,camera)
                timings['collection_seconds']=time.monotonic()-began
                timings['total_seconds']=time.monotonic()-launch_started
                write(output/'timing.json',timings)
                if json.loads((output/'progress.json').read_text()).get('status')=='failed':raise SystemExit(2)
            except BaseException as error:
                write(output/'progress.json',{'status':'failed','message':str(error)})
                raise
    except BaseException as error:
        write(output/'progress.json',{'status':'failed','message':str(error)})
        raise
    progress=json.loads((output/'progress.json').read_text())
    return 0 if progress['status'] in ('completed','cancelled') else 2


if __name__=='__main__':sys.exit(main())
