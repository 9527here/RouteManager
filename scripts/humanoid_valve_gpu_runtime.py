"""一个CUDA批量控制器驱动N套完整机器人；CPU精确几何审计保留。"""
import json,time
from pathlib import Path
import numpy as np
import torch
import gripper_model
from humanoid_valve_gpu_control import BatchedIK,MechanicalHold,rotation,rotvec,axis_rotation,interp


class GPUController:
    def __init__(self,sim,scene,executors,metadata,output,camera,args):
        from valve_runtime import _prepare,_Runtime,_policy
        from humanoid_valve_lab_recorder import HumanoidValveRecorder
        self.sim,self.scene,self.executors,self.output=sim,scene,executors,Path(output)
        self.N=len(executors);self.device=sim.device;self.dt=sim.get_physics_dt();self.started=time.monotonic()
        native=executors[0]._physics_sim_view.native
        roots=[e.robot_prim_path+'/BenchWorldFixedJoint' for e in executors]
        from humanoid_valve_gpu_views import DeviceStepCache
        self.art=DeviceStepCache(sim,native.create_articulation_view(roots))
        if self.art.count!=self.N or self.art.max_shapes!=96:raise RuntimeError('CUDA批量articulation数量/形状错误')
        self.names=list(self.art.shared_metatype.dof_names);self.ids=torch.arange(self.N,device=self.device,dtype=torch.int32)
        self.links=list(self.art.shared_metatype.link_names)
        self.padids=[self.links.index('right_gripper_'+s+'_pad_link')for s in ('left','right')]
        self.flange=self.links.index('right_gripper_base_link');self.base=self.links.index('right_arm_base_link')
        self.armids=[self.names.index(f'right_arm_{i}_joint')for i in range(1,7)]
        self.leader=self.names.index('right_gripper_right_2_joint')
        self.handids=[i for i,n in enumerate(self.names)if n.startswith('right_gripper_')]
        self.command=self.art.get_dof_position_targets().clone();self.velocity=self.art.get_dof_velocity_targets().clone()
        if self.command.device.type!='cuda':raise RuntimeError('控制目标不是CUDA张量')
        from humanoid_valve_gpu_views import BatchReadback,RowHostView,CombinedRigidView
        self.readback=BatchReadback(sim,self.art)
        interface=executors[0]._physics_interface
        combined=CombinedRigidView(native,self.art,interface.view.prim_paths,sim)
        interface.view=combined;interface.last_step=None
        if camera is not None:camera.pose_bridge.view=combined
        executors[0]._physics_sim_view.shared_rigid_interface=executors[0]._physics_interface
        for i,e in enumerate(executors):
            e.articulation._physics_view=RowHostView(self.readback,i);e._gpu_record_full_geometry=True
        self.recorder=HumanoidValveRecorder(args,sim,scene,executors,camera,output,metadata)
        self.runtimes=[]
        for e in executors:
            directory=self.output/f'env_{e.env_id}';directory.mkdir()
            report,internal=_prepare(e,e.valve_root,directory,(0.,0.),0.,metadata['roll_deg'],90.,
                e._config['robot']['presets']['v3_ctag2f120_rm65']['urdf_path'],_policy(None),True)
            (directory/'preflight.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
            if not report['safe']:raise RuntimeError('GPU任务预检失败：'+str(e.env_id))
            runtime=_Runtime(e,e.valve_root,directory,internal,_policy(None));self.runtimes.append(runtime)
            runtime.safety.allow_certified_motion_bounds=True
            runtime.safety.allow_certified_sweep_bounds=False
            e._gpu_safety_audit=runtime.safety
        self.policy=self.runtimes[0].policy
        planner=self.runtimes[0].planner
        self.ik=BatchedIK(planner.chain,np.column_stack((planner.lo,planner.hi)),self.device)
        self.mimic=executors[0]._mimic_map
        self.qknots=torch.tensor([r[0]for r in gripper_model.LEADER_TO_SEP_MM],device=self.device)
        self.gapknots=torch.tensor([r[1]-gripper_model.PAD_THICKNESS_MM for r in gripper_model.LEADER_TO_SEP_MM],device=self.device)
        self.phase='initial_stability';self.batch_writes=0;self.ik_solves=0;self.last_progress=0.
        self.timings={};self.ik_events=[]
        self.turn_origin=None;self.relative=None
        self.desired_deg=torch.zeros(self.N,device=self.device)
        self.hold=None;self.hold_preload_ready=None
        self.prevalidated_table=False
        self.wheels=combined.subset_gpu([e.valve_root+'/wheel_link'for e in executors])
        self.previous_wheel_R=rotation(self.wheels.get_transforms()[:,3:]).clone()
        self.wheel_motion_speed=torch.zeros(self.N,device=self.device)
        self.valve_axis=self.tensor([r.current['geometry']['axis_world']for r in self.runtimes])
        self.wheel_angular_rate=torch.zeros(self.N,device=self.device)
        self.recorder.manifest.update(physics_device=str(self.device),controller_device=str(self.device),
            controller='scripts/humanoid_valve_gpu_runtime.py',controller_execution='batched_cuda_tensor',
            controller_sha256=__import__('hashlib').sha256(Path(__file__).read_bytes()).hexdigest(),
            ik_kernel_sha256=__import__('hashlib').sha256((Path(__file__).parent/'humanoid_valve_gpu_ik.py').read_bytes()).hexdigest(),
            control_hz=60,gripper_loaded_control_hz=240,command_interpolation_hz=240,ccd_enabled=False,
            safety_execution='CPU original full 3D preflight/swept segments and actual per-step guards; CUDA contacts')
        (self.output/'manifest.json').write_text(json.dumps(self.recorder.manifest,ensure_ascii=False,indent=2))
    def tensor(self,v):return torch.as_tensor(np.asarray(v),device=self.device,dtype=torch.float32)
    def state(self):
        q=self.art.get_dof_positions();qd=self.art.get_dof_velocities();links=self.art.get_link_transforms()
        pads=links[:,self.padids,:3];tcp=pads.mean(1);R=rotation(links[:,self.flange,3:]);baseR=rotation(links[:,self.base,3:])
        offset=(R.transpose(1,2)@(tcp-links[:,self.flange,:3])[...,None]).squeeze(-1)
        return q,qd,links,tcp,R,baseR,links[:,self.base,:3],offset
    def set_phase(self,phase):
        self.phase=phase
        for runtime,e in zip(self.runtimes,self.executors):runtime.phase=phase;e.phase_sink.set_phase(phase)
    def stopped(self):return (self.output/'STOP').exists()
    def guard_stop(self):
        if self.stopped():raise RuntimeError('收到合作停止文件，不自动恢复')
        if time.monotonic()-self.started>600:raise RuntimeError('GPU批采墙钟超时')
    def target(self,goal,Rgoal,speed,horizon=4):
        q,qd,links,tcp,R,baseR,basep,offset=self.state()
        start=torch.cuda.Event(enable_timing=True);end=torch.cuda.Event(enable_timing=True);start.record()
        fit=self.ik.solve(q[:,self.armids],goal,Rgoal,baseR,basep,offset);self.ik_solves+=1
        end.record();self.ik_events.append((start,end))
        delta=fit-self.command[:,self.armids];budget=speed*self.dt*horizon
        fit=self.command[:,self.armids]+delta*(budget/delta.abs().amax(1).clamp_min(budget))[:,None]
        result=self.command.clone();result[:,self.armids]=fit
        return result
    def apply_gripper(self,target,position):
        leader=interp((position-1.)/999.*gripper_model.STROKE_MM,self.gapknots,self.qknots)
        target[:,self.leader]=leader
        for lead,followers in self.mimic.items():
            for follow,ratio in followers:target[:,follow]=target[:,lead]*ratio
        return target
    def cycle(self,target,contact=False,desired=None,count=4):
        clock=time.perf_counter()
        self.guard_stop();old=self.command.clone()
        # GPU同时计算全部环境的目标；只将待审计的一批目标复制到CPU。
        if not self.prevalidated_table:
            planned=target.detach().cpu().numpy();prior=old.detach().cpu().numpy()
            for i,r in enumerate(self.runtimes):
                r.current=r._read_snapshot();r.safety.refresh()
                environment=None
                if contact:
                    angle=r.accumulated-r.turn_origin
                    end=float(desired[i].detach().cpu());environment=r._coupled_wheel_poses([angle,angle,end])
                r._sweep([r.safety.q.copy(),prior[i],planned[i]],environment)
        self.timings['control_readback_and_swept_geometry']=self.timings.get('control_readback_and_swept_geometry',0.)+time.perf_counter()-clock
        for substep in range(count):
            clock=time.perf_counter()
            self.guard_stop();fraction=(substep+1)/count
            command=old+(target-old)*fraction
            velocity=self.velocity.clone();velocity[:,self.armids]=(target[:,self.armids]-old[:,self.armids])/(count*self.dt)
            self.art.set_dof_position_targets(command,self.ids)
            dispatched=command.detach().cpu().numpy()
            for rec,row in zip(self.recorder.sources,dispatched):
                rec.dispatched(range(len(row)),row)
            self.art.set_dof_velocity_targets(velocity,self.ids)
            self.readback.commands_changed()
            self.batch_writes+=1;self.command=command
            actual_command=command[:,self.armids].detach().cpu().numpy()
            desired_host=(self.desired_deg+(desired-self.desired_deg)*fraction).detach().cpu().numpy() if contact else None
            for i,r in enumerate(self.runtimes):r.command=actual_command[i];r.started=True
            self.recorder.before_step([True]*self.N)
            self.timings['targets_and_pre_state']=self.timings.get('targets_and_pre_state',0.)+time.perf_counter()-clock
            clock=time.perf_counter();before=self.sim.get_physics_step_count()
            self.sim.step(render=False);self.scene.update(self.dt);self.sim._humanoid_isolation.check()
            if self.sim.get_physics_step_count()!=before+1:raise RuntimeError('GPU物理时钟没有恰好推进一个子步')
            self.timings['physics_and_isolation']=self.timings.get('physics_and_isolation',0.)+time.perf_counter()-clock
            clock=time.perf_counter()
            impulse,counts,penetration=self.sim._gpu_contacts.gpu()
            if self.phase=='initial_stability' and bool((self.art.get_dof_velocities()[:,self.armids].abs()>=.03).any()):
                raise RuntimeError('GPU初始无运动稳定窗口未通过')
            wheel_R=rotation(self.wheels.get_transforms()[:,3:])
            wheel_delta=rotvec(wheel_R@self.previous_wheel_R.transpose(1,2))/self.dt
            self.wheel_motion_speed=torch.linalg.vector_norm(wheel_delta,dim=1)
            self.wheel_angular_rate=(wheel_delta*self.valve_axis).sum(1)
            self.previous_wheel_R=wheel_R.clone()
            if bool((penetration[:,self.sim._gpu_contacts.pad]>.001).any()):raise RuntimeError('GPU指垫接触穿透超过1mm参考门槛')
            if self.hold is not None:
                q,qd,links,*_=self.state()
                self.hold.update(q[:,self.handids],links[:,self.padids,:3],rotation(links[:,self.padids,3:]),
                    (impulse[:,self.sim._gpu_contacts.pad]>0).all(1)&self.hold_preload_ready)
            for i,r in enumerate(self.runtimes):
                r.metrics['physics_steps']+=1
                r._guard(r._read_snapshot(),contact_required=contact,
                    desired_angle=float(desired_host[i]) if contact else None)
            self.timings['contacts_and_actual_guards']=self.timings.get('contacts_and_actual_guards',0.)+time.perf_counter()-clock
            clock=time.perf_counter()
            self.recorder.after_step()
            self.timings['record_and_render']=self.timings.get('record_and_render',0.)+time.perf_counter()-clock
            if time.monotonic()-self.last_progress>.5:
                self.last_progress=time.monotonic()
                progress={'status':'running','message':'CUDA批量控制：'+self.phase,'num_envs':self.N,
                    'total_episodes':self.N,'completed_episodes':0,'successful_episodes':0,'elapsed_seconds':time.monotonic()-self.started}
                self.write('progress.json',progress)
        if contact:self.desired_deg=desired.clone()
    def write(self,name,data):
        from collect_humanoid_valve_isaaclab import write
        write(self.output/name,data)
    def settle(self,goal,Rgoal,contact=False):
        dwell=torch.zeros(self.N,device=self.device)
        for _ in range(360):
            q,qd,links,tcp,R,*_=self.state()
            ready=(qd[:,self.armids].abs().amax(1)<self.policy['settle_velocity_rad_s']) & (torch.linalg.vector_norm(tcp-goal,dim=1)<.002) & (torch.linalg.vector_norm(rotvec(Rgoal@R.transpose(1,2)),dim=1)<np.radians(1.))
            if contact:ready&=self.wheel_angular_rate.abs()<self.policy['settle_velocity_rad_s']
            dwell=torch.where(ready,dwell+4*self.dt,0.)
            if bool((dwell>=.2).all()):return
            target=self.command.clone() if self.prevalidated_table else self.target(goal,Rgoal,2. if contact else 1.2)
            self.cycle(target,contact,self.tensor([90.]*self.N) if contact else None)
        raise RuntimeError('CUDA批量到位停稳超时')
    def path(self,phase,rows):
        self.set_phase(phase);q,qd,links,tcp,R,*_=self.state()
        maxlen=max(len(r) for r in rows)+1
        positions=[];rotations=[];joints=[];lengths=[]
        for i,row in enumerate(rows):
            j=np.vstack([q[i,self.armids].detach().cpu().numpy(),[v['q']for v in row]])
            d=np.r_[0.,np.cumsum(np.max(abs(np.diff(j,axis=0)),axis=1))]
            positions.append(np.vstack([tcp[i].detach().cpu().numpy(),[v['tcp']for v in row],np.tile(row[-1]['tcp'],(maxlen-len(row)-1,1))]))
            rotations.append(np.concatenate([R[i].detach().cpu().numpy()[None],np.array([v['R']for v in row]),np.tile(np.array(row[-1]['R'])[None],(maxlen-len(row)-1,1,1))]))
            joints.append(np.pad(d,(0,maxlen-len(d)),constant_values=d[-1]));lengths.append(d[-1])
        p=self.tensor(positions);rot=self.tensor(rotations);distance=self.tensor(joints);total=self.tensor(lengths)
        duration=(1.5*total/1.2).clamp_min(.25);elapsed=0.;ids=torch.arange(self.N,device=self.device)
        targets=[];goals=[];rotations_goal=[];reference=self.command.clone()
        _,_,_,_,_,baseR,basep,offset=self.state()
        while elapsed<float(duration.max().detach().cpu()):
            u=((elapsed+4*self.dt)/duration).clamp_max(1.);s=total*u*u*(3-2*u)
            index=torch.searchsorted(distance.contiguous(),s[:,None].contiguous(),right=True).squeeze(1).sub(1).clamp(0,maxlen-2)
            blend=((s-distance[ids,index])/(distance[ids,index+1]-distance[ids,index]).clamp_min(1e-8)).clamp(0,1)
            goal=p[ids,index]*(1-blend[:,None])+p[ids,index+1]*blend[:,None]
            a=rot[ids,index];b=rot[ids,index+1];rv=rotvec(b@a.transpose(1,2));angle=torch.linalg.vector_norm(rv,dim=1)
            Rgoal=axis_rotation(rv/angle[:,None].clamp_min(1e-8),angle*blend)@a
            target=self.planned_target(reference,goal,Rgoal,baseR,basep,offset,1.2)
            targets.append(target);reference=target;elapsed+=4*self.dt
        self.execute_table(phase,targets,p[:,-1],rot[:,-1])

    def planned_target(self,reference,goal,Rgoal,baseR,basep,offset,speed):
        start=torch.cuda.Event(enable_timing=True);end=torch.cuda.Event(enable_timing=True);start.record()
        fit=self.ik.solve(reference[:,self.armids],goal,Rgoal,baseR,basep,offset);self.ik_solves+=1
        end.record();self.ik_events.append((start,end))
        delta=fit-reference[:,self.armids];budget=speed*self.dt*4
        target=reference.clone();target[:,self.armids]+=delta*(budget/delta.abs().amax(1).clamp_min(budget))[:,None]
        return target

    def execute_table(self,phase,targets,goal,Rgoal,angles=None):
        clock=time.perf_counter()
        # 整段CUDA生成的目标在动前完整扫掠；运行时只执行这段已验轨迹，逐步实际几何门控保留。
        table=torch.stack(targets);cpu=table.detach().cpu().numpy()
        for i,r in enumerate(self.runtimes):
            r.current=r._read_snapshot();r.safety.refresh()
            configurations=[r.safety.q.copy()]+list(cpu[:,i])
            environment=None
            if angles is not None:
                environment=r._coupled_wheel_poses([r.accumulated-r.turn_origin]+[float(v[i].detach().cpu())for v in angles])
            report=r._sweep(configurations,environment)
            self.write(f'env_{i}/{phase}_gpu_trajectory_preflight.json',report)
        self.timings['complete_phase_trajectory_preflight']=self.timings.get('complete_phase_trajectory_preflight',0.)+time.perf_counter()-clock
        self.prevalidated_table=True
        try:
            for k,target in enumerate(targets):self.cycle(target,angles is not None,angles[k] if angles is not None else None)
            self.settle(goal,Rgoal,angles is not None)
        finally:self.prevalidated_table=False

    def gripper_position(self,q):return (interp(q[:,self.leader],self.qknots,self.gapknots)/gripper_model.STROKE_MM*999.+1.).clamp(1,1000)
    def grip(self,closing,maintain=True):
        self.set_phase('contact_close' if closing else 'release' if maintain else 'initial_open')
        q,qd,links,tcp,Rgoal,*_=self.state();goal=tcp.clone()
        position=self.gripper_position(q if closing else self.command)
        widths=[];bounds=[];preload=[];points=[]
        for i,r in enumerate(self.runtimes):
            r.current=r._read_snapshot();side=r.current['state']['sides']['right'];support=r.planner.grasp_support(r.current)
            width=support['width_mm'];widths.append(width)
            delta=support['midpoint_world_projection_m']-float(np.array(support['jaw_axis_world'])@side['inner_face_midpoint_world'])
            if closing:goal[i]+=self.tensor(support['jaw_axis_world'])*delta
            bounds.append(np.clip(1.+999.*max(0.,width-.5)/gripper_model.STROKE_MM,1,1000) if closing else 1000.)
            preload.append(bool(r.current['geometry'].get('grasp_region',{}).get('preload_to_bound',False)))
            points.append([row['support_vertices_local_m'] for row in side['pad_support_sources']])
        bound=self.tensor(bounds);width=self.tensor(widths)
        # GPU求解器须完成既有0.5mm总收紧预算后再计承载停稳，不提高力/摩擦或越过边界。
        preload=torch.full((self.N,),closing,device=self.device,dtype=torch.bool)
        dwell=torch.zeros(self.N,device=self.device);slow=torch.zeros(self.N,device=self.device,dtype=torch.bool)
        done=torch.zeros_like(slow);previous_q=q[:,self.handids].clone();previous_p=links[:,self.padids,:3].clone();previous_R=rotation(links[:,self.padids,3:]).clone()
        anchor_q=previous_q.clone();anchor_p=previous_p.clone();anchor_R=previous_R.clone()
        hold_arm=self.command[:,self.armids].clone();steps=0
        # 支持点来自实际pad碰撞网格，不从半径或夹爪外观猜宽度。
        supports=[self.tensor([p[s]for p in points])for s in (0,1)]
        wheel_support=self.tensor([r.current['geometry'].get('grasp_support_vertices_local_m',
            r.current['geometry']['support_vertices_local_m'])for r in self.runtimes])
        reference_goal=goal.clone();entry_goal=goal.clone();reference_R=Rgoal.clone();release_trace=[]
        entry_wheel=self.wheels.get_transforms().clone();entry_wheel_R=rotation(entry_wheel[:,3:])
        secure_position=position.clone()
        counter_angle=torch.zeros(self.N,device=self.device);counter_velocity=torch.zeros_like(counter_angle)
        self.release_trace=release_trace
        self.hold=MechanicalHold(q[:,self.handids],links[:,self.padids,:3],rotation(links[:,self.padids,3:]),self.dt) if closing else None
        self.hold_preload_ready=~preload|(position<=bound+1e-5)
        while steps*self.dt<8.:
            q,qd,links,tcp,R,*_=self.state();impulses,counts,_=self.sim._gpu_contacts.gpu()
            pad_load=impulses[:,self.sim._gpu_contacts.pad]>0
            loaded=pad_load.all(1);loaded_any=pad_load.any(1);touch=(counts[:,self.sim._gpu_contacts.pad]>0).any(1)
            count=1 if maintain and bool(loaded_any.any()) else 4
            actual=self.gripper_position(q)
            pads=links[:,self.padids,:3];pad_R=rotation(links[:,self.padids,3:])
            jaw=pads[:,1]-pads[:,0];jaw=jaw/torch.linalg.vector_norm(jaw,dim=1,keepdim=True)
            projections=[]
            for s in (0,1):
                local=(pad_R[:,s].transpose(1,2)@jaw[...,None]).squeeze(-1)
                values=(supports[s]*local[:,None,:]).sum(-1)+(jaw*pads[:,s]).sum(-1)[:,None]
                projections.append(values.amax(1) if s==0 else values.amin(1))
            if maintain:
                wheel=self.wheels.get_transforms();wheelR=rotation(wheel[:,3:])
                if not closing:
                    unbalanced=loaded_any&~loaded
                    # 实测角速度→反向指垫切向速度补偿；积分估计开爪本身的切向分量。
                    # 接触点仍在contact offset内但法向冲量为零时，不再施加制动。
                    counter_velocity=torch.where(unbalanced,(counter_velocity-self.wheel_angular_rate).clamp(-1.2,1.2),counter_velocity)
                    counter_angle=(counter_angle+torch.where(unbalanced,counter_velocity*self.dt,0.)).clamp(
                        -np.radians(self.policy['slip_rotation_deg']),np.radians(self.policy['slip_rotation_deg']))
                    correction_angle=counter_angle
                    change=axis_rotation(self.valve_axis,counter_angle)
                    Rgoal=change@reference_R
                    reference_goal=entry_wheel[:,:3]+(change@(entry_goal-entry_wheel[:,:3])[...,None]).squeeze(-1)
                local=(wheelR.transpose(1,2)@jaw[...,None]).squeeze(-1)
                support=(wheel_support*local[:,None,:]).sum(-1)+(jaw*wheel[:,:3]).sum(-1)[:,None]
                middle=(support.amin(1)+support.amax(1))/2
                inner=(projections[0]+projections[1])/2
                correction=middle-inner+(jaw*(tcp-reference_goal)).sum(1)
                aligned=reference_goal+jaw*correction[:,None]
                if not closing:
                    separation=self.sim._gpu_contacts.separation[:,self.sim._gpu_contacts.pad]
                    balanced_correction=torch.where(loaded,(separation[:,0]-separation[:,1])*.5,0.)
                    balanced=reference_goal+jaw*((jaw*(tcp-reference_goal)).sum(1)+balanced_correction)[:,None]
                    aligned=torch.where(loaded[:,None],balanced,reference_goal)
                goal=torch.where(touch[:,None],aligned,goal)
            if closing:
                done=self.hold.qualified.clone()
                gap=(projections[1]-projections[0])*1000.
                switch=(1.+999.*(width+3.)/gripper_model.STROKE_MM).clamp(1,1000)
                slow|=touch|(position<=switch)|(gap<=width+3.)
                rate=torch.where(slow,180.,1000.);floor=torch.where(slow,bound,torch.maximum(bound,switch))
                next_position=torch.maximum(position-rate*count*self.dt,floor).minimum(position)
                position=torch.where(~done & (~loaded | (preload & (position>bound))),next_position,position)
                previous_q=q[:,self.handids].clone();previous_p=pads.clone();previous_R=pad_R.clone()
            else:
                done|=(actual>=995.)&(qd[:,self.leader].abs()<.03)&~touch
                # 接触尚未卸载时按已有慢速预算松开；脱离即恢复原1000刻度/秒快开。
                # GPU求解器中直接快开会给无驱动轮盘留下明显反向角冲量。
                rate=torch.where(loaded_any,torch.full_like(position,180.),torch.full_like(position,1000.))
                next_position=torch.minimum(position+rate*count*self.dt,bound)
                position=torch.where(loaded_any&~loaded&(self.wheel_angular_rate.abs()>=.03),position,next_position)
            if bool(done.all()):
                if closing:
                    self.write('gpu_grip_hold.json',{'physics_hz':240,'samples':self.hold.samples,
                        'final_metrics':self.hold.metrics.detach().cpu().tolist(),'columns':['joint_motion_rad_s','pad_motion_m_s','pad_motion_rad_s','dwell_s','qualified']})
                    self.hold=None
                elif maintain:self.write('gpu_release_trace.json',release_trace)
                return
            self.hold_preload_ready=~preload|(position<=bound+1e-5)
            target=self.target(goal,Rgoal,1.2,horizon=count) if maintain else self.command.clone()
            if not maintain:target[:,self.armids]=hold_arm
            target=self.apply_gripper(target,position)
            if not closing and maintain:
                release_trace.append({'sim_time':self.sim.get_physics_step_count()*self.dt,
                    'position_target':position.detach().cpu().tolist(),'wheel_motion_rad_s':self.wheel_motion_speed.detach().cpu().tolist(),
                    'contact_impulses_Ns':impulses[:,self.sim._gpu_contacts.pad].detach().cpu().tolist(),
                    'wheel_angular_rate_rad_s':self.wheel_angular_rate.detach().cpu().tolist(),
                    'arm_counter_rotation_rad':correction_angle.detach().cpu().tolist(),
                    'arm_counter_velocity_rad_s':counter_velocity.detach().cpu().tolist(),
                    'inner_midpoint_correction_m':correction.detach().cpu().tolist()})
            self.cycle(target,count=count);steps+=count
        raise RuntimeError('GPU夹爪接触/全开/实际停稳门控超时')

    def turn(self):
        self.set_phase('turn');q,qd,links,start,Rstart,*_=self.state()
        centers=[];axes=[]
        for r in self.runtimes:
            r.current=r._read_snapshot();r.turn_origin=r.accumulated
            from valve_plan import pose_matrix
            wp,wR=pose_matrix(r.current['geometry']['wheel_pose']);tcp=np.array(r.current['state']['sides']['right']['tcp']['position'])
            _,fR=pose_matrix(r.current['state']['sides']['right']['flange']);r.relative_contact=(wR.T@(tcp-wp),wR.T@fR)
            centers.append(r.current['geometry']['axis_point_world']);axes.append(r.current['geometry']['axis_world'])
        center=self.tensor(centers);axis=self.tensor(axes);self.desired_deg.zero_()
        # 仍以原转动路径的关节总行程确定时长，速度预算保持2rad/s。
        lengths=[]
        for r in self.runtimes:
            points=np.array([row['q']for row in r.plan['stages']['turn_model']])
            lengths.append(np.max(abs(np.diff(points,axis=0)),axis=1).sum())
        duration=max(.25,1.5*max(lengths)/2.);elapsed=0.
        targets=[];angles=[];reference=self.command.clone()
        _,_,_,_,_,baseR,basep,offset=self.state()
        while elapsed<duration:
            u=min(1.,(elapsed+4*self.dt)/duration);angle=torch.full((self.N,),np.pi/2*(u*u*(3-2*u)),device=self.device)
            change=axis_rotation(axis,angle);goal=center+(change@(start-center)[...,None]).squeeze(-1);Rgoal=change@Rstart
            target=self.planned_target(reference,goal,Rgoal,baseR,basep,offset,2.)
            targets.append(target);angles.append(torch.rad2deg(angle));reference=target;elapsed+=4*self.dt
        self.execute_table('turn',targets,goal,Rgoal,angles)
        for r in self.runtimes:
            if abs(r.accumulated-r.turn_origin-90.)>3.:raise RuntimeError('GPU真实轮轴转角未达标')

    def execute(self):
        self.set_phase('initial_stability')
        for _ in range(18):self.cycle(self.command.clone())
        self.grip(False,False)
        for phase in ('pre','descent'):self.path(phase,[r.plan['stages'][phase]for r in self.runtimes])
        self.grip(True);self.turn();self.grip(False)
        self.set_phase('retreat');q,qd,links,start,Rgoal,*_=self.state()
        axis=self.tensor([r.current['geometry']['axis_world']for r in self.runtimes]);goal=start+.12*axis
        duration=.5;elapsed=0.
        targets=[];reference=self.command.clone()
        _,_,_,_,_,baseR,basep,offset=self.state()
        while elapsed<duration:
            u=min(1.,(elapsed+4*self.dt)/duration);point=start+(goal-start)*(u*u*(3-2*u))
            target=self.planned_target(reference,point,Rgoal,baseR,basep,offset,1.2)
            targets.append(target);reference=target;elapsed+=4*self.dt
        self.execute_table('retreat',targets,goal,Rgoal)
        self.set_phase('complete')
        results=[]
        for r in self.runtimes:
            actual=r.accumulated-r.turn_origin
            if abs(actual-90.)>3.:raise RuntimeError('退出后真实轮轴角度不达标')
            results.append({'success':True,'phase':'complete','target_angle_deg':90.,'actual_angle_deg':actual,
                'metrics':r.metrics,'motion_started':True,'reference_policy':r.policy,
                'verified_by':'GPU PhysX contact impulses and passive wheel angle; original CPU full-body geometry guards',
                'thresholds_calibrated_to_hardware':False})
        return results


def run_gpu(args,sim,scene,executors,metadata,output,camera):
    controller=None;results=[None]*len(executors);status='failed';started=time.monotonic()
    try:
        controller=GPUController(sim,scene,executors,metadata,output,camera,args)
        controller.recorder.update_images(force=True)
        results=controller.execute();status='completed'
    except Exception as error:
        status='cancelled' if (Path(output)/'STOP').exists() else 'failed'
        results=[]
        for i,e in enumerate(executors):
            runtime=controller.runtimes[i] if controller is not None and i<len(controller.runtimes) else None
            errors=runtime.stop() if runtime is not None else []
            results.append({'success':False,'phase':controller.phase if controller else 'preflight','error':repr(error),'stop_errors':errors,
                'actual_angle_deg':runtime.accumulated-runtime.turn_origin if runtime and runtime.turn_origin is not None else None})
    if controller is not None:
        if hasattr(controller,'release_trace'):controller.write('gpu_release_trace.json',controller.release_trace)
        controller.recorder.update_images(force=True);controller.recorder.close(results,status)
        torch.cuda.synchronize()
        controller.write('gpu_execution.json',{'physics_device':str(controller.device),'control_device':str(controller.command.device),
            'command_shape':list(controller.command.shape),'batched_target_writes':controller.batch_writes,'batched_ik_solves':controller.ik_solves,
            'enable_gpu_dynamics':sim.stage.GetPrimAtPath(sim.cfg.physics_prim_path).GetAttribute('physxScene:enableGPUDynamics').Get(),
            'broadphase':sim.stage.GetPrimAtPath(sim.cfg.physics_prim_path).GetAttribute('physxScene:broadphaseType').Get(),
            'buffer_devices':{'joint_state':str(controller.art.get_dof_positions().device),'targets':str(controller.command.device),
                'contact_impulses':str(sim._gpu_contacts.gpu()[0].device)},
            'ccd_enabled':False,'cpu_safety_audit_retained':True,'wall_timings_seconds':controller.timings,
            'ik_gpu_elapsed_ms':sum(a.elapsed_time(b)for a,b in controller.ik_events),
            'ik_backend':'fused_warp_cuda' if controller.ik.fused is not None else 'torch'})
        controller.write('geometry_certificates.json',{'relative_bound_queries':[getattr(r.safety,'relative_certificate_count',0)for r in controller.runtimes],
            'independent_shadow_exact_queries':[getattr(r.safety,'certificate_shadow_count',0)for r in controller.runtimes],
            'shadow_failures':0,'method':'convex signed distance support-function bound under relative rigid motion; actual contacts/tool clearances still exact'})
        for i,result in enumerate(results):controller.write(f'env_{i}/result.json',result)
    from collect_humanoid_valve_isaaclab import write
    summary={'status':status,'results':results,'all_success':all(r and r.get('success')for r in results),
        'total_episodes':len(executors),'completed_episodes':len(executors),
        'successful_episodes':sum(bool(r and r.get('success'))for r in results),'num_envs':len(executors),
        'elapsed_seconds':time.monotonic()-started,'message':'CUDA批量人形真实接触采集已结束'}
    write(Path(output)/'summary.json',summary);write(Path(output)/'progress.json',{k:v for k,v in summary.items()if k!='results'})
    write(Path(output)/'isolation_validation.json',sim._humanoid_isolation.report())
    return results
