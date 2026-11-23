"""独立读盘核对逐环境随机参数、原生灯光链接及实际训练画面差异。"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import h5py
import numpy as np
from humanoid_valve_lab_visuals import configurations,EYE


if __package__:
    from .humanoid_valve_lab_recorder import audit_path, rgb_samples
else:
    from humanoid_valve_lab_recorder import audit_path, rgb_samples


def validate(root):
    root=Path(root);manifest=json.loads((root/'manifest.json').read_text());errors=[]
    spec=manifest.get('visual_randomization');reports=[]
    def check(value,reason):
        if not value:errors.append(reason)
    check(manifest.get('simulation_processes')==1,'不是单进程环境克隆')
    check(manifest.get('render_product_count')==1 and manifest.get('camera_render_layout')=='tiled','未使用单个平铺渲染产品')
    if not spec:return {'pass':False,'failures':errors+['缺少视觉随机化元数据']}
    check(spec['workcell_signatures_before']==spec['workcell_signatures_after'],'随机化更改了机器人/阀门资产')
    expected=configurations(spec['master_seed'],manifest['num_envs'])
    images=[]
    with h5py.File(audit_path(root,manifest)) as file:
        for row,wanted in zip(spec['environments'],expected):
            i=row['env_id'];prefix=f'环境{i}：';env=f'/World/envs/env_{i}'
            check(row['seed']==wanted['seed'] and row['scene']==wanted['scene'],prefix+'种子或场景不能复现')
            check(row['floor']['floor_style']==wanted['floor']['floor_style'],prefix+'地坪不能复现')
            check(all(row['floor'].get(k)==v for k,v in wanted['floor'].items()),prefix+'地坪实际采样参数不能复现')
            check(row['lights']==wanted['lights'],prefix+'顶部灯采样不能复现')
            check(not any(row[k] for k in ('physics_randomized','robot_randomized','valve_randomized')),prefix+'物理参与随机化')
            check(len(row.get('applied_lights',[]))==9,prefix+'缺少9盏原生顶部灯反馈')
            for actual,sampled in zip(row.get('applied_lights',[]),row['lights']):
                check(actual['includes']==[env],prefix+'灯光串环境')
                local=np.array(actual['position_world'])-manifest['origins_world'][i]
                check(np.allclose(local,sampled['position_m'],atol=1e-6),prefix+'灯不在本环境顶部')
                check(np.allclose(actual['direction_world'],sampled['direction_local'],atol=1e-6),prefix+'灯方向未应用')
                check(abs(actual['intensity']-sampled['intensity'])<.01 and
                    abs(actual['temperature_kelvin']-sampled['temperature'])<.01,prefix+'灯光强度/色温未应用')
            for key,sha in [('scene_path','scene_sha256')]:
                background=row['background'];check(hashlib.sha256(Path(background[key]).read_bytes()).hexdigest()==background[sha],prefix+'背景缓存hash变化')
            floor=row['floor'];check(hashlib.sha256(Path(floor['texture']).read_bytes()).hexdigest()==floor['texture_sha256'],prefix+'地坪纹理hash变化')
            group=file[f'episodes/{i:06d}'];metadata=json.loads(group.attrs['metadata_json'])
            check(metadata.get('visual_randomization')==row,prefix+'回合缺少实际随机参数')
            camera=file['camera/world_matrix'][i][3,:3]-manifest['origins_world'][i]
            check(np.allclose(camera,EYE,atol=1e-6),prefix+'采集相机相对位置被随机化')
            frames,_=rgb_samples(root,manifest,group,i)
            images.append(frames[0])
            reports.append({'env_id':i,'seed':row['seed'],'scene':row['scene']['id'],
                'floor':floor['floor_style'],'assets':len(row['background']['parts']),'top_lights':len(row.get('applied_lights',[]))})
    differences=[]
    for i in range(len(images)):
        for j in range(i):
            a,b=images[i][240:,:180].astype(float),images[j][240:,:180].astype(float)
            delta=np.max(np.abs(a-b),axis=2);fraction=float((delta>12).mean())
            check(fraction>.1,f'环境{i}/{j}地坪/背景图像缺少实际差异')
            differences.append({'environments':[i,j],'changed_pixel_fraction':fraction})
    return {'pass':not errors,'failures':errors,'environments':reports,'image_differences':differences}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('root',type=Path);args=parser.parse_args()
    report=validate(args.root);(args.root/'visual_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False,indent=2));raise SystemExit(0 if report['pass'] else 1)
