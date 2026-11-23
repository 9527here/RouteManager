"""独立读盘验收人形真实阀门批采，不以进程退出或画面代替接触成功。"""
import argparse
import sys
import json
from pathlib import Path
import numpy as np
import h5py
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scipy.spatial.transform import Rotation


if __package__:
    from .humanoid_valve_lab_recorder import audit_path, rgb_samples
else:
    from humanoid_valve_lab_recorder import audit_path, rgb_samples


def validate(root,allow_interrupted=False):
    root=Path(root)
    manifest=json.loads((root/'manifest.json').read_text())
    summary=json.loads((root/'summary.json').read_text())
    clones=json.loads((root/'clone_validation.json').read_text())
    errors=[];reports=[]
    def check(condition,message):
        if not condition:errors.append(message)
    check(manifest['execution_mode']=='robot_contact' and manifest['robot_contact_demonstration'] is True,'不是人形接触数据')
    check(1<=manifest['num_envs']<=4,'环境数为空或超出首版范围')
    check(clones.get('pass') is True,'克隆初态验证失败')
    if manifest.get('environment_spacing_m'):
        isolation=json.loads((root/'isolation_validation.json').read_text())
        check(isolation.get('pass') is True and isolation.get('robot_collision_counts')==[96]*manifest['num_envs'],
            '环境隔离证明未覆盖实例化/隐藏碰撞体')
        local_counts=[]
        for i in range(manifest['num_envs']):
            scene=json.loads((root/f'env_{i}/geometry/snapshot.json').read_text())
            local_counts.append(scene['coverage']['all_shapes'])
            check(scene['coverage']['robot_shapes']==96,'环境局部窄相未覆盖96个机器人碰撞体')
        check(isolation['all_collision_shapes']==1+sum(n-1 for n in local_counts),
            '隔离证明与局部窄相的碰撞体总数不一致')
    with h5py.File(audit_path(root,manifest),'r') as file:
        check(file.attrs['schema']==manifest['schema'],'HDF5协议不符')
        check(len(file['episodes'])==manifest['num_envs'],'缺失环境回合')
        for key,group in file['episodes'].items():
            before=len(errors)
            metadata=json.loads(group.attrs['metadata_json']);env_id=metadata['env_id'];result=metadata['result']
            prefix=f'环境{env_id}：'
            q=group['q'][:];next_q=group['next_q'][:];time=group['time'][:];next_time=group['next_time'][:]
            phase=np.char.decode(group['phase'][:]);names=metadata['joint_names'];contact=group['contacts'][:]
            check(len(q)>1 and q.shape[1]==50 and next_q.shape==q.shape,prefix+'状态维度/数量错误')
            check(len(q)==metadata['frame_count'],prefix+'帧数标记不符')
            check(len(names)==50 and len(set(names))==50,prefix+'关节名不符')
            for name in ('q','qd','next_q','next_qd','action_position_target','action_velocity_target','contacts','tcp','root_pose','wheel_rotation_deg'):
                check(len(group[name])==len(q) and np.isfinite(group[name][:]).all(),prefix+name+'数据缺失/非有限')
            check(np.all(np.diff(time)>0) and np.allclose(np.diff(time),1/240,atol=1e-9),prefix+'物理时钟丢步/重复')
            check(np.allclose(next_time-time,1/240,atol=1e-9),prefix+'pre/action/post不属于同一物理步')
            check(contact.shape==(len(q),7) and np.all(contact[:,:3]>=0),prefix+'接触字段/单位数据无效')
            check(np.all((contact[:,0]>0)==contact[:,5].astype(bool)) and np.all((contact[:,1]>0)==contact[:,6].astype(bool)),prefix+'承载标记与实际正冲量矛盾')
            success=bool(result and result.get('success'))
            check(bool(metadata['success'])==success,prefix+'成功标签与原执行器结果矛盾')
            check(metadata['robot_root'].startswith(f'/World/envs/env_{env_id}/') and
                metadata['valve_root'].startswith(f'/World/envs/env_{env_id}/'),prefix+'机器人/阀门命名空间不属于本环境')
            if not allow_interrupted or success:
                check(success,prefix+'原执行器反馈未成功')
                for required in ('initial_stability','pre','descent','contact_close','turn','release','retreat'):
                    check(np.any(phase==required),prefix+'缺少阶段'+required)
                for required in ('pre','descent'):
                    selected=phase==required
                    check(np.any(selected) and np.min(group['gripper_position'][:][selected])>=995,prefix+required+'提前收爪')
                turn=phase=='turn'
                check(np.any(turn) and np.any(np.all(contact[turn,5:7]>0,axis=1)),prefix+'未证实转动时双指承载')
                missing=0;maximum=0
                for loaded in np.all(contact[turn,5:7]>0,axis=1):
                    missing=0 if loaded else missing+1;maximum=max(maximum,missing)
                check(maximum/240<=.15+1e-9,prefix+'转动时持续丢失双指承载')
                check(np.max(contact[turn,2],initial=0.)==0,prefix+'非指垫机器人部件承载')
                check(abs(float(result.get('actual_angle_deg',0.))-90.)<=3.,prefix+'实际阀门转角未达标')
                check(abs(float(group['wheel_rotation_deg'][-1])-90.)<=3.,prefix+'独立角度轨迹终态未达标')
                release=np.flatnonzero(phase=='release')
                if len(release):
                    last=release[-1];leader=names.index('right_gripper_right_2_joint')
                    check(group['gripper_position'][last]>=995 and not contact[last,3:5].any()
                        and abs(group['next_qd'][last,leader])<.03,prefix+'退出前未全开停稳/脱离')
            root_poses=group['root_pose'][:]
            drift=float(np.linalg.norm(root_poses[:,:3]-root_poses[0,:3],axis=1).max())
            check(drift<=.001,prefix+'固定底盘漂移')
            uncontrolled=[j for j,n in enumerate(names) if not n.startswith(('right_arm_','right_gripper_'))]
            targets=group['action_position_target'][:]
            check(np.max(abs(targets[:,uncontrolled]-targets[0,uncontrolled]))<1e-6,prefix+'无关关节目标被改动')
            rgb_count=0;image_motion_fraction=None;render_error_m=None
            if manifest['schema']=='humanoid_valve_physics_audit_v1' and not manifest['rgb']:
                from scripts.human_episode_replay import validate as validate_source
                source=validate_source(root/'episodes'/(manifest['source_episode_ids'][env_id]+'.hdf5'))
                check(source['quality_status']=='PASS',prefix+'源轨迹采集质量无效')
            if manifest['rgb']:
                check('rgb_state_index' in group,prefix+'缺少RGB物理状态索引')
                if 'rgb_state_index' in group:
                    indices=group['rgb_state_index'][:];rgb_count=len(indices)
                    rgb_frames,pixel_indices=rgb_samples(root,manifest,group,env_id)
                    check(rgb_count>1 and len(indices)==rgb_count,prefix+'RGB数量错误')
                    check(np.all(np.diff(indices)>0) and np.all(np.diff(group['rgb_time'][:])>0),prefix+'RGB终帧重复/时间戳未递增')
                    check(np.all(indices>=0) and np.all(indices<len(q)),prefix+'RGB索引越界')
                    check(np.allclose(group['rgb_time'][:],next_time[indices],atol=1e-9),prefix+'RGB与post-state时间不符')
                    check('rgb_render_pad_positions' in group and 'pad_positions' in group,prefix+'缺少可视/物理指垫位姿核对')
                    if 'rgb_render_pad_positions' in group:
                        error=np.linalg.norm(group['rgb_render_pad_positions'][:]-group['pad_positions'][:][indices],axis=2)
                        render_error_m=float(error.max())
                        check(np.isfinite(error).all() and error.max()<1e-6,prefix+'渲染指垫与物理指垫错位')
                    if success and 'camera/world_matrix' in file:
                        initial=np.flatnonzero(phase[pixel_indices]=='initial_stability')
                        descended=np.flatnonzero(phase[pixel_indices]=='descent')
                        if len(initial) and len(descended):
                            first,last=int(initial[len(initial)//2]),int(descended[-1])
                            tcp=group['tcp'][pixel_indices[first],:3]
                            camera=np.r_[tcp,1.]@np.linalg.inv(file['camera/world_matrix'][env_id])
                            intrinsics=file['camera/intrinsics'][env_id]
                            u=int(round(intrinsics[0,0]*camera[0]/-camera[2]+intrinsics[0,2]))
                            v=int(round(intrinsics[1,2]-intrinsics[1,1]*camera[1]/-camera[2]))
                            a=rgb_frames[first,max(0,v-18):v+5,max(0,u-16):u+17].astype(float)
                            b=rgb_frames[last,max(0,v-18):v+5,max(0,u-16):u+17].astype(float)
                            changed=float((np.max(abs(a-b),axis=2)>12).mean())
                            image_motion_fraction=changed
                            # 本固定相机/阀门1的旧手指区域；阀门在其下方，不以轮盘或噪声代替机械臂运动。
                            check(changed>.10,prefix+'下降时机械臂图像未随物理运动变化')
                    means=[];stds=[]
                    for chunk in range(0,len(rgb_frames),32):
                        rgb=rgb_frames[chunk:chunk+32]
                        means.extend(rgb.mean(axis=(1,2,3)));stds.extend(rgb.std(axis=(1,2,3)))
                    check(min(means)>5 and min(stds)>2,prefix+'RGB含黑帧/纯色帧')
            else:check('rgb' not in group,prefix+'未启用RGB却保存训练图像')
            reports.append({'env_id':env_id,'pass':len(errors)==before,'success':success,'states':len(q),'rgb':rgb_count,
                'actual_angle_deg':result.get('actual_angle_deg') if result else None,
                'base_drift_m':drift,'turn_bilateral_load_samples':int(np.all(contact[phase=='turn',5:7]>0,axis=1).sum()),
                'render_pad_max_error_m':render_error_m,'rgb_hand_motion_fraction':image_motion_fraction})
    return {'pass':not errors,'failures':errors,'environments':reports,'num_envs':manifest['num_envs'],
        'execution_mode':manifest['execution_mode'],'cancelled':summary['status']=='cancelled'}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--allow-interrupted',action='store_true')
    args=parser.parse_args()
    try:report=validate(args.directory,args.allow_interrupted)
    except Exception as error:report={'pass':False,'failures':[str(error)]}
    (args.directory/'validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False,indent=2))
    return 0 if report['pass'] else 2


if __name__=='__main__':raise SystemExit(main())
