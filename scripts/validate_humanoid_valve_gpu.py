"""GPU执行证据及采样后独立精确凸几何复核；不以CUDA配置名判通过。"""
import argparse,json,sys
from pathlib import Path
import h5py
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from valve_safety import ValveSafety,_matrix


if __package__:
    from .humanoid_valve_lab_recorder import audit_path
else:
    from humanoid_valve_lab_recorder import audit_path


def validate(root,stride=8,allow_interrupted=False):
    root=Path(root);manifest=json.loads((root/'manifest.json').read_text());execution=json.loads((root/'gpu_execution.json').read_text())
    errors=[];rows=[]
    def check(condition,reason):
        if not condition:errors.append(reason)
    check(execution['enable_gpu_dynamics'] is True and execution.get('broadphase')=='GPU','未实测GPU物理后端')
    check(all(str(v).startswith('cuda:')for v in execution.get('buffer_devices',{}).values()) and
        len(execution.get('buffer_devices',{}))==3,'关节/目标/接触缓冲未全驻留CUDA')
    check(execution['ik_backend']=='fused_warp_cuda','不是融合CUDA批量IK')
    check(execution['command_shape']==[manifest['num_envs'],50],'没有批量50DOF目标矩阵')
    check(manifest.get('ccd_enabled') is False,'GPU CCD后端差异未记录')
    hold=json.loads((root/'gpu_grip_hold.json').read_text()) if (root/'gpu_grip_hold.json').exists() else None
    summary=json.loads((root/'summary.json').read_text())
    if not allow_interrupted or summary['all_success']:
        check(hold is not None and hold['physics_hz']==240,'缺少逐物理步夹持停稳记录')
        if hold:
            values=np.array(hold['final_metrics']);check(np.all(values[:,3]>=.15)and np.all(values[:,4]==1),'夹稳窗口未通过')
    with h5py.File(audit_path(root,manifest))as file:
        for i in range(manifest['num_envs']):
            group=file[f'episodes/{i:06d}'];meta=json.loads(group.attrs['metadata_json'])
            check(len(group['q'])==execution['batched_target_writes'],'批量下发数与物理步记录不符')
            check('robot_link_transforms' in group and 'rigid_feedback_transforms' in group,'缺少原生全身位姿复核数据')
            check(np.max(group['pad_penetration_m'][:])<=.001+1e-8,'原生接触穿深超过1mm')
            for phase in ('pre','descent','turn','retreat'):
                path=root/f'env_{i}/{phase}_gpu_trajectory_preflight.json'
                if not allow_interrupted or meta['success']:
                    check(path.is_file()and json.loads(path.read_text())['safe'],f'环境{i}缺少完整{phase}轨迹扫掠')
            safety=ValveSafety(directory=root/f'env_{i}/geometry',policy_path=root/f'policy_env_{i}.json')
            preflight=json.loads((root/f'env_{i}/preflight.json').read_text());policy=meta['result'].get('reference_policy',{})
            if not policy:
                from valve_runtime import REFERENCE_POLICY
                policy=REFERENCE_POLICY
            kwargs={k:policy[k]for k in ('environment_margin_m','self_margin_m','contact_penetration_m')}
            kwargs.update(contact_pairs=preflight['contact_pairs'],clearance_overrides=preflight['tool_backing_clearance_overrides'],
                invariant_assembly_reference=preflight['invariant_assembly_reference'])
            steps=sorted(set(range(0,len(group['q']),stride))|{len(group['q'])-1});failed=[]
            links=manifest['robot_link_paths'][i];rigids=manifest['rigid_feedback_paths'][i]
            for index in steps:
                poses=dict(safety.model.poses0)
                for paths,key in ((links,'robot_link_transforms'),(rigids,'rigid_feedback_transforms')):
                    for path,pose in zip(paths,group[key][index]):poses[path]=_matrix(pose[:3],pose[3:])
                safety.poses=poses;safety.q=group['next_q'][index].astype(float)
                report=safety.check_configuration(poses=poses,q=safety.q,**kwargs)
                if not report['safe']:failed.append({'state_index':index,'violations':report['violations'][:3]})
            check(not failed,f'环境{i}独立精确几何复核失败')
            rows.append({'env_id':i,'exact_geometry_frames':len(steps),'failures':failed[:5]})
    return {'pass':not errors,'failures':errors,'environments':rows,'stride':stride,'gpu_execution':execution,
        'geometry_method':'独立CPU Coal精确距离；读取HDF5原生全身刚体位姿，关闭所有距离下界缓存'}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('directory',type=Path)
    parser.add_argument('--stride',type=int,default=8);parser.add_argument('--allow-interrupted',action='store_true');args=parser.parse_args()
    if args.stride<1:parser.error('stride须为正整数')
    try:report=validate(args.directory,args.stride,args.allow_interrupted)
    except Exception as error:report={'pass':False,'failures':[repr(error)]}
    (args.directory/'gpu_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False,indent=2));raise SystemExit(0 if report['pass'] else 2)
