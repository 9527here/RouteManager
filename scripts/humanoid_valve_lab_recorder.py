"""逐物理步保存真实人形/被动阀门/接触；成像独立于控制推进。"""
import hashlib
import json
import os
from pathlib import Path
import time
import uuid
import numpy as np

PHASES={'initializing':'预检','initial_stability':'初始停稳','initial_open':'全开夹爪',
    'pre':'全开接近','descent':'全开下降','contact_close':'闭爪夹稳','turn':'真实接触转动',
    'release':'张开并脱离','retreat':'退出','complete':'完成','stopped':'已停止'}


class HumanoidValveRecorder:
    def __init__(self,args,sim,scene,executors,camera,output,metadata):
        import h5py
        from valve_feedback import capture
        from valve_feedback_cache import FeedbackReader
        self.args,self.sim,self.scene,self.executors,self.camera=args,sim,scene,executors,camera
        self.output=Path(output)
        self.readers=[FeedbackReader(e,e.valve_root,capture(e,e.valve_root)) for e in executors]
        for executor,reader in zip(executors,self.readers):executor._shared_valve_feedback_reader=reader
        self.snapshots=[reader() for reader in self.readers]
        self.records=[[] for _ in executors]
        self.rgb_indices=[[] for _ in executors]
        self.rgb_times=[[] for _ in executors]
        self.rgb_render_pads=[[] for _ in executors]
        self.previous_angle=[s['wheel_angle_deg_wrapped'] for s in self.snapshots]
        self.rotation=np.zeros(len(executors))
        self.sequence=0;self.next_preview=0.
        self.pending=None
        import xml.etree.ElementTree as ET
        joint_types={joint.get('name'):joint.get('type') for joint in ET.parse(metadata['snapshot']['state'].get('urdf',
            executors[0]._config['robot']['presets']['v3_ctag2f120_rm65']['urdf_path'])).getroot().findall('joint')}
        episode_ids=[f'valve_{i}_{uuid.uuid4().hex}' for i in range(len(executors))]
        manifest={'schema':'humanoid_valve_physics_audit_v1','source_episode_ids':episode_ids,'framework':'Isaac Lab 3.0','simulator':'Isaac Sim 6.2',
            'execution_mode':'robot_contact','robot_contact_demonstration':True,
            'calibrated_to_user_hardware':False,'num_envs':len(executors),'episodes_per_env':1,
            'physics_hz':240,'state_hz':240,'rgb_hz':30 if args.rgb else 0,'rgb':args.rgb,
            'preview':args.preview,'target_angle_deg':90.,'valve_drive_present':False,
            'simulation_processes':1,'simulation_pid':os.getpid(),'environment_spacing_m':float(scene.cfg.env_spacing),
            'visual_randomization':metadata.get('visuals'),'lossless_compression':'lzf',
            'controller':'scripts/valve_runtime.py','controller_sha256':hashlib.sha256((Path(__file__).parent/'valve_runtime.py').read_bytes()).hexdigest(),
            'source_asset_sha256':metadata['asset_sha256'],'reference_snapshot_sha256':metadata['reference_snapshot_sha256'],
            'runtime_parameters_sha256':metadata['runtime_parameters_sha256'],'urdf_sha256':metadata['urdf_sha256'],
            'joint_names':[list(e.articulation.dof_names) for e in executors],
            'joint_units':{name:'m' if joint_types[name]=='prismatic' else 'rad' for name in executors[0].articulation.dof_names},
            'pose_quaternion_order':'wxyz','world_up_axis':'Z','contact_impulse_units':'N*s',
            'origins_world':scene.env_origins.cpu().numpy().tolist(),
            'camera_positions_world':[p.tolist() for p in camera.positions] if camera else [],
            'render_product_count':len(camera.products) if camera else 0,
            'camera_render_layout':'tiled' if camera and camera.tiled else 'separate',
            'robot_link_paths':[r.paths for r in self.readers],
            'rigid_feedback_paths':[list(r.rigid_indices)for r in self.readers],
            'transition_semantics':'q/qd/action_targets -> next_q/next_qd in the same 1/240s physics step; RGB at next_time'}
        (self.output/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
        self.manifest=manifest
        from scripts.human_episode_recorder import HumanEpisodeRecorder
        self.sources=[]
        self.ends=[None]*len(executors)
        self.audit_uri='assets/valve_physics.h5'
        self.audit_partial=self.output/'assets/.valve_physics.partial'
        self.file=h5py.File(self.audit_partial,'x')
        for i,e in enumerate(executors):
            rec=HumanEpisodeRecorder(e,self.output/episode_ids[i],'humanoid_valve_1_positive',
                camera_paths=('third_person',) if args.rgb else (),external_cameras=True,
                joint_units=[manifest['joint_units'][n] for n in e.articulation.dof_names])
            meta=dict(instruction='用右臂夹持阀门一并正转90度',robot_model='v3_ctag2f120_rm65',
                arms=['right_arm'],control_source='program',control_state='active',scene_mode='fixed_valve_bench',
                urdf_sha256=metadata['urdf_sha256'],source_asset_sha256=metadata['source_sha256'],
                runtime_parameters_sha256=metadata['runtime_parameters_sha256'],env_id=i,
                origin_world=manifest['origins_world'][i],execution_mode='robot_contact',seed=args.seed)
            if metadata.get('visuals'):
                meta['genie']=metadata['visuals']['environments'][i]
            rec.start(meta)
            rec.writer.simulation['assets']=[dict(uri=Path(metadata['asset']).relative_to(self.output).as_posix(),
                sha256=metadata['asset_sha256'],asset_type='workcell_usd')]
            self.sources.append(rec)
            e.phase_sink.dispatched=rec.dispatched
        for key in ('schema','execution_mode','robot_contact_demonstration','physics_hz'):self.file.attrs[key]=manifest[key]
        if camera:
            self.file.create_dataset('camera/intrinsics',data=np.asarray(camera.intrinsics))
            self.file.create_dataset('camera/world_matrix',data=np.asarray(camera.world_matrices))
            self.file['camera'].attrs['convention']='USD camera -Z forward/+Y up; Gf row vectors p_world=p_local@world_matrix'
        self.groups=[self.file.create_group(f'episodes/{i:06d}') for i in range(len(executors))]
        self.written=[0]*len(executors);self.images_written=[0]*len(executors)

    def before_step(self,active):
        self.pending=[]
        for i,(active_now,executor) in enumerate(zip(active,self.executors)):
            if not active_now and self.ends[i] is None:
                self.ends[i]=self.sources[i].writer.now()
            view=executor.articulation._physics_view
            self.pending.append({'active':active_now,'time':executor.world.current_time,
                'q':view.get_dof_positions().reshape(-1).copy(),
                'qd':view.get_dof_velocities().reshape(-1).copy(),
                'action_position_target':view.get_dof_position_targets().reshape(-1).copy(),
                'action_velocity_target':view.get_dof_velocity_targets().reshape(-1).copy(),
                'phase':executor.phase_sink.phase})

    def after_step(self):
        for i,(pending,reader,executor) in enumerate(zip(self.pending,self.readers,self.executors)):
            if not pending['active']:continue
            snapshot=reader();self.snapshots[i]=snapshot
            rec=self.sources[i]
            stamp=rec.writer.now()
            state=snapshot['state'];contacts=snapshot['contacts']
            source_ns=round(state['sim_time']*1_000_000_000)
            rec.feedback(state['positions'],state['velocities'],state.get('efforts'),stamp,source_ns)
            for side,hand in state['sides'].items():
                for kind in ('flange','tcp'):
                    pose=hand[kind]
                    rec.pose(side,kind,pose['position'],pose['orientation'],stamp,source_ns)
                rec.measured_gap(side,hand['inner_face_gap_mm']*.001,stamp,source_ns)
            rec.set_phase(pending['phase'])
            angle=snapshot['wheel_angle_deg_wrapped']
            self.rotation[i]+=(angle-self.previous_angle[i]+180)%360-180
            self.previous_angle[i]=angle
            tcp=state['sides']['right']['tcp'];root=snapshot['base_pose']
            row={k:v for k,v in pending.items() if k!='active'}
            row.update(next_time=executor.world.current_time,
                next_q=np.array(state['positions'],np.float32),next_qd=np.array(state['velocities'],np.float32),
                tcp=np.array([*tcp['position'],*tcp['orientation']],np.float32),
                pad_positions=np.array([state['sides']['right']['pad_poses'][side]['position'] for side in ('left','right')],np.float32),
                root_pose=np.array([*root['position'],*root['orientation']],np.float32),
                wheel_angle_deg=float(angle),wheel_rotation_deg=float(self.rotation[i]),
                gripper_position=float(state['sides']['right']['gripper']['position']),
                contacts=np.array([contacts['left_pad_normal_impulse_Ns'],contacts['right_pad_normal_impulse_Ns'],
                    contacts['unexpected_robot_normal_impulse_Ns'],contacts['left_pad_touching'],contacts['right_pad_touching'],
                    contacts['left_pad_load_bearing'],contacts['right_pad_load_bearing']],np.float32))
            if 'left_pad_penetration_m' in contacts:
                row['pad_penetration_m']=np.array([contacts['left_pad_penetration_m'],contacts['right_pad_penetration_m']],np.float32)
            if getattr(executor,'_gpu_record_full_geometry',False):
                row['robot_link_transforms']=reader.robot_transforms.copy()
                row['rigid_feedback_transforms']=np.array([[*reader.rigid_poses[p]['position'],
                    *reader.rigid_poses[p]['orientation'][1:],reader.rigid_poses[p]['orientation'][0]]for p in reader.rigid_indices],np.float32)
                report=executor._gpu_safety_audit.last_report or {}
                row['geometry_audit_counts']=np.array([report.get('coal_distance_calls',0),
                    report.get('certified_motion_distance_bound_hits',0)],np.int32)
            if not all(np.isfinite(v).all() for k,v in row.items() if k!='phase'):
                raise RuntimeError('采集反馈非有限，停止并保留部分数据')
            self.records[i].append(row)
        self.update_images()
        if self.sim.get_physics_step_count()%120==0:self.flush()

    def flush(self):
        for i,(group,records) in enumerate(zip(self.groups,self.records)):
            if len(records)>self.written[i]:
                for key in records[0]:
                    values=np.asarray([r[key] for r in records[self.written[i]:]],dtype='S32' if key=='phase' else None)
                    if key not in group:
                        group.create_dataset(key,shape=(0,*values.shape[1:]),maxshape=(None,*values.shape[1:]),
                            dtype=values.dtype,compression='lzf')
                    dataset=group[key];dataset.resize((len(records),*values.shape[1:]));dataset[self.written[i]:]=values
                self.written[i]=len(records)
            if len(self.rgb_indices[i])>self.images_written[i]:
                arrays={'rgb_state_index':np.asarray(self.rgb_indices[i][self.images_written[i]:],np.int64),
                    'rgb_time':np.asarray(self.rgb_times[i][self.images_written[i]:],np.float64)}
                arrays['rgb_render_pad_positions']=np.asarray(self.rgb_render_pads[i][self.images_written[i]:],np.float64)
                for key,values in arrays.items():
                    if key not in group:
                        group.create_dataset(key,shape=(0,*values.shape[1:]),maxshape=(None,*values.shape[1:]),
                            dtype=values.dtype,compression='lzf',chunks=True)
                    dataset=group[key];dataset.resize((len(self.rgb_indices[i]),*values.shape[1:]));dataset[self.images_written[i]:]=values
                self.images_written[i]=len(self.rgb_indices[i])
        self.file.flush()

    def update_images(self,force=False):
        if self.camera is None:return
        rgb_due=self.args.rgb and self.sim.get_physics_step_count()%8==0 and self.pending is not None
        preview_due=self.args.preview and (force or time.monotonic()>=self.next_preview)
        # 训练RGB已开启时，预览只复用同一次成像；不在采样间隙额外渲染四路。
        if not (rgb_due or (preview_due and (not self.args.rgb or force))):return
        step=self.sim.get_physics_step_count()
        self.sim.render()
        images=self.camera.read_rgb()
        received=time.monotonic_ns()
        if self.sim.get_physics_step_count()!=step:raise RuntimeError('成像意外推进物理，拒绝时间错配')
        if images is None:
            if rgb_due:
                for rec,row in zip(self.sources,self.pending):
                    if row['active']:
                        rec.problem('应到 RGB 帧未收到', lost=1)
            return
        if rgb_due:
            for i,pending in enumerate(self.pending):
                if (pending['active'] and self.records[i] and
                        (not self.rgb_indices[i] or self.rgb_indices[i][-1]!=len(self.records[i])-1)):
                    rec=self.sources[i]
                    prim=self.camera.paths[i]
                    calib=dict(status='known',camera_frame=prim,parent_frame='world',
                        intrinsics=np.asarray(self.camera.intrinsics[i]).tolist(),distortion=None,
                        parent_T_camera=np.asarray(self.camera.world_matrices[i]).T.tolist())
                    rec.image('third_person',images[i],received-rec.writer.origin,
                        round(self.executors[i].world.current_time*1_000_000_000),calib,'isaac_simulation_time')
                    self.rgb_indices[i].append(len(self.records[i])-1)
                    self.rgb_times[i].append(self.executors[i].world.current_time)
                    self.rgb_render_pads[i].append(self.camera.pose_bridge.pad_positions()[i].copy())
        if preview_due:
            from l3_live_preview import publish_frame
            rows=[]
            for i,(snapshot,executor) in enumerate(zip(self.snapshots,self.executors)):
                contacts=snapshot['contacts']
                rows.append({'env_id':i,'task_id':'humanoid_valve_1_positive','task_name':'人形真实接触：阀门1正转90°',
                    'kind':'humanoid_valve','phase_label':PHASES.get(executor.phase_sink.phase,executor.phase_sink.phase),
                    'feedback':[float(self.rotation[i]),float(snapshot['state']['sides']['right']['gripper']['position']),
                        float(contacts['left_pad_normal_impulse_Ns']),float(contacts['right_pad_normal_impulse_Ns'])],
                    'origin_world':self.scene.env_origins[i].cpu().numpy().tolist(),
                    'camera_position_world':self.camera.positions[i].tolist(),
                    'robot_root':executor.robot_prim_path,'valve_root':executor.valve_root})
            self.sequence+=1
            publish_frame(self.output,images,rows,self.sequence,self.executors[0].world.current_time,len(self.executors))
            self.next_preview=time.monotonic()+.25

    def close(self,results,status):
        from scripts.human_episode_store import fingerprint, sync
        ends=[end if end is not None else rec.writer.now() for end,rec in zip(self.ends,self.sources)]
        self.flush()
        for i,records in enumerate(self.records):
            metadata={'env_id':i,'robot_root':self.executors[i].robot_prim_path,'valve_root':self.executors[i].valve_root,
                'joint_names':list(self.executors[i].articulation.dof_names),'execution_mode':'robot_contact',
                'robot_contact_demonstration':True,'success':bool(results[i] and results[i].get('success')),
                'result':results[i],'frame_count':len(records)}
            if self.manifest.get('visual_randomization'):
                metadata['visual_randomization']=self.manifest['visual_randomization']['environments'][i]
            self.groups[i].attrs['metadata_json']=json.dumps(metadata,ensure_ascii=False)
        self.file.attrs['status']=status
        self.file.flush();self.file.close()
        sync(self.audit_partial)
        audit=self.output/self.audit_uri
        self.audit_partial.rename(audit)
        sync(audit.parent)
        shared=dict(uri=self.audit_uri,sha256=fingerprint(audit)['sha256'],asset_type='valve_physics_audit')
        errors=[]
        for i,(rec,result,end) in enumerate(zip(self.sources,results,ends)):
            rec.writer.simulation['assets'].append(shared)
            finished=bool(result and result.get('success'))
            terminal='completed' if finished else 'interrupted' if status=='cancelled' else 'failed'
            row=rec.finish(terminal,result,end_ns=end)
            del self.executors[i].phase_sink.dispatched
            if row['recording_status']=='failed':
                errors.extend(row['errors'])
        for reader in self.readers:reader.close()
        if errors:
            raise RuntimeError('；'.join(errors))
        from l3_live_preview import LivePreview
        LivePreview(self.output,None,len(self.executors)).finish(status)

    def abort(self, error):
        # 控制/采样故障发生后，尽量封存此前收到的行。已开始失败的发布不可隐式重试。
        if not self.file:
            return
        for rec in self.sources:
            rec.problem('物理步或采集流程异常中止: '+str(error))
        try:
            self.close([{'error':str(error)} for _ in self.sources],'failed')
        except Exception as sealing_error:
            if self.file:
                self.file.close()
            for rec in self.sources:
                rec.writer.close()
            if not all(rec.episode_path.is_file() for rec in self.sources):
                error.add_note('中止封存失败，保留临时文件: '+str(sealing_error))


def audit_path(root, manifest):
    if manifest['schema']=='humanoid_valve_contact_v1':
        return root/'episodes.h5'
    if manifest['schema']!='humanoid_valve_physics_audit_v1':
        raise ValueError('不支持的人形阀门物理验收版本')
    return root/'assets/valve_physics.h5'


def rgb_samples(root, manifest, group, env_id):
    """返回保存的真实画面及其物理状态行。黑色占位和重复使用的来源行不参与运动复核。"""
    if manifest['schema']=='humanoid_valve_contact_v1':
        return group['rgb'],group['rgb_state_index'][:]
    import h5py
    from scripts.human_episode_store import read_json
    from scripts.human_episode_video import decoded_frames
    from scripts.human_episode_replay import validate
    path=root/'episodes'/(manifest['source_episode_ids'][env_id]+'.hdf5')
    info=validate(path)
    if info['quality_status']!='PASS':
        raise ValueError(f"{path}: {info['quality']}")
    key='observation.images.third_person'
    with h5py.File(path,'r') as source:
        aligned=source['aligned']
        video=read_json(aligned,'videos_json')[key]
        raw=video['source_path']
        ts=source[raw+'/source_timestamp_ns'][:]
        if not np.array_equal(ts,np.rint(group['rgb_time'][:]*1e9).astype(np.int64)):
            raise ValueError(f'{path}: 视频源时刻与物理证据不符')
        rows=aligned['source_indices'+raw][:]
        valid=aligned['valid/'+key][:]
    keep={}
    for i in np.flatnonzero(valid):
        keep.setdefault(int(rows[i]),int(i))
    take=set(keep.values())
    frames=[frame for i,frame in enumerate(decoded_frames(root/video['asset']['uri'],video['width'],video['height']))
            if i in take]
    return np.asarray(frames),group['rgb_state_index'][:][list(keep)]
