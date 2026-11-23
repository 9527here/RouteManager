"""用240Hz原生连杆反馈和实际三角网格复核夹爪/外壳净空，不改物理参数。"""
import argparse
import json
from pathlib import Path
import numpy as np


def audit(directory,cases=('before','after'),expected_changing_steps=480):
    import coal
    from scipy.spatial.transform import Rotation
    directory=Path(directory)
    metadata=json.loads((directory/'geometry.json').read_text())
    arrays=np.load(directory/'geometry.npz')
    shapes=[]
    model_cache={}
    import hashlib
    def add_shape(row,vertices,faces):
        digest=hashlib.sha256(vertices.tobytes()+faces.tobytes()).hexdigest()
        if digest not in model_cache:
            vs=coal.StdVec_Vec3s();vs.extend(vertices)
            ts=coal.StdVec_Triangle();ts.extend([coal.Triangle(*map(int,x)) for x in faces])
            model=coal.BVHModelOBBRSS();model.beginModel(len(faces),len(vertices));model.addSubModel(vs,ts);model.endModel()
            model_cache[digest]=model
        shapes.append({**row,'v':vertices,'f':faces,'geom':model_cache[digest],
                       'center':(vertices.min(0)+vertices.max(0))/2,
                       'half':np.ptp(vertices,axis=0)/2})
    for row in metadata['shapes']:
        add_shape(row,arrays[row['key']+'_v'],arrays[row['key']+'_f'])
    ordinary_count=len(shapes)
    camera_shapes={}
    for side,wrist in [('left','Z6'),('right','Y6')]:
        base=next(s for s in shapes[:ordinary_count] if s['body_name']==wrist)
        # CAD相机整个外壳在x<-38mm；保留所有跨界三角形，额外包含部分支架。
        mask=np.min(base['v'][base['f'],0],axis=1)<-.038
        assert mask.sum()>20000
        camera_shapes[side]=len(shapes)
        add_shape({**base,'path':base['path']+'/CameraAndSupportRegion'},base['v'],base['f'][mask])
        # 压缩未引用点，保证包络只对应选出的相机/支架区域。
        current=shapes[-1];used=np.unique(current['f']);points=current['v'][used]
        current['center']=(points.min(0)+points.max(0))/2;current['half']=np.ptp(points,axis=0)/2
    moving=[i for i,s in enumerate(shapes[:ordinary_count]) if s['gripper'] and not s['body_name'].endswith('_base_link')]
    bases=[i for i,s in enumerate(shapes[:ordinary_count]) if s['gripper'] and s['body_name'].endswith('_base_link')]
    shells=[i for i,s in enumerate(shapes[:ordinary_count]) if not s['gripper']]
    pairs_moving=[(a,b) for a in moving for b in shells]
    pairs_base=[];pairs_camera=[]
    for a in bases:
        side='left' if shapes[a]['body_name'].startswith('left') else 'right'
        wrist='Z6' if side=='left' else 'Y6'
        pairs_base.extend((a,b) for b in shells if shapes[b]['body_name']!=wrist)
        pairs_camera.append((a,camera_shapes[side]))
    request=coal.DistanceRequest();request.enable_nearest_points=True
    results={}
    for case in cases:
        native=np.load(directory/(case+'_native.npz'))
        info=json.loads((directory/(case+'_native.json')).read_text())
        poses=native['poses'];body_paths=info['body_paths']
        rotations=Rotation.from_quat(poses[:,:,3:].reshape(-1,4)).as_matrix().reshape(len(poses),-1,3,3)
        positions=poses[:,:,:3]
        ids=np.asarray([body_paths.index(s['body']) for s in shapes])
        rs=rotations[:,ids];ps=positions[:,ids]
        centers=np.array([s['center'] for s in shapes]);half=np.array([s['half'] for s in shapes])
        center=np.einsum('fsij,sj->fsi',rs,centers)+ps
        extent=np.einsum('fsij,sj->fsi',np.abs(rs),half)
        low,high=center-extent,center+extent
        def scan(pairs,label):
            pairs=np.asarray(pairs,dtype=int)
            i,j=pairs.T
            separation=np.maximum(np.maximum(low[:,i]-high[:,j],low[:,j]-high[:,i]),0.)
            bounds=np.linalg.norm(separation,axis=2)
            order=np.argsort(bounds.ravel())
            best=float('inf');best_row=None;queries=0
            for flat in order:
                frame,pair=divmod(int(flat),len(pairs))
                if float(bounds[frame,pair])>=best:break
                a,b=map(int,pairs[pair]);sa,sb=shapes[a],shapes[b]
                ta=coal.Transform3s(rs[frame,a],ps[frame,a]);tb=coal.Transform3s(rs[frame,b],ps[frame,b])
                result=coal.DistanceResult()
                d=float(coal.distance(sa['geom'],ta,sb['geom'],tb,request,result))
                queries+=1
                if d<best:
                    best=d;best_row={'distance_m':d,'frame':frame,'time':float(native['time'][frame]),
                        'gripper_body':sa['body_name'],'shell_body':sb['body_name'],
                        'shape_a':sa['path'],'shape_b':sb['path']}
                if d<=0.:break
            row={'minimum':best_row,'exact_triangle_queries':queries,'frame_pair_lower_bounds':int(bounds.size),
                 'all_frame_pairs_proven_clear':bool(best>0.)}
            print(case,label,row,flush=True)
            return row
        moving_result=scan(pairs_moving,'moving_vs_shell')
        base_result=scan(pairs_base,'base_vs_other_shell')
        camera_result=scan(pairs_camera,'base_vs_camera_support')
        mount=[]
        for a in bases:
            side='left' if shapes[a]['body_name'].startswith('left') else 'right'
            sign=1 if side=='left' else -1
            wrist='Z6' if side=='left' else 'Y6'
            b=next(i for i in shells if shapes[i]['body_name']==wrist)
            # 单独证明允许接触的法兰面没有体积穿透，不能把整个腕部当豁免区。
            rel_r=np.einsum('fji,fjk->fik',rs[:,b],rs[:,a])
            rel_t=np.einsum('fji,fj->fi',rs[:,b],ps[:,a]-ps[:,b])
            wrist_end=float(np.max(shapes[b]['v'][:,1]*sign))
            minimum=float('inf')
            for start in range(0,len(poses),128):
                stop=min(start+128,len(poses))
                projected=shapes[a]['v']@(rel_r[start:stop,1,:]*sign).T+(rel_t[start:stop,1]*sign)
                minimum=min(minimum,float(projected.min()-wrist_end))
            mount.append({'side':side,'minimum_separating_plane_gap_m':minimum,
                'allowed_contact':'仅原生输出法兰端面；完整相机/支架另作三角网格检查',
                'numeric_tolerance_m':2e-5,'passed':minimum>=-2e-5})
        # 表面点的逐帧位移界：网格位于其局部包围盒内，八角点界覆盖整个表面。
        import itertools
        max_motion=0.
        for i in moving+shells:
            corners=np.array(list(itertools.product(*zip(shapes[i]['center']-shapes[i]['half'],shapes[i]['center']+shapes[i]['half']))))
            world=np.einsum('fij,cj->fci',rs[:,i],corners)+ps[:,i,None,:]
            max_motion=max(max_motion,float(np.linalg.norm(np.diff(world,axis=0),axis=2).max()))
        minimum=moving_result['minimum']['distance_m']
        step_bound_passed=minimum>2*max_motion
        passed=all(x['all_frame_pairs_proven_clear'] for x in [moving_result,base_result,camera_result]) and all(x['passed'] for x in mount) and step_bound_passed
        leader=info['dof_names'].index('left_gripper_right_2_joint')
        changing=np.abs(np.diff(native['targets'][:,leader]))>1e-10
        changing_dt=np.diff(native['time'])[changing]
        if expected_changing_steps is not None:assert changing.sum()==expected_changing_steps
        assert changing.sum()>0 and np.allclose(changing_dt,1/240,atol=1e-8)
        results[case]={'passed':passed,'frames':len(poses),'moving_vs_shell':moving_result,
            'base_vs_other_shell':base_result,'base_vs_camera_support':camera_result,
            'mount_plane':mount,'maximum_surface_motion_per_recorded_step_m':max_motion,
            'clearance_exceeds_twice_maximum_step_motion':step_bound_passed,
            'moving_target_steps':int(changing.sum()),'moving_step_dt_min':float(changing_dt.min()),'moving_step_dt_max':float(changing_dt.max()),
            'actual_pose_source':'开合推进段每240Hz步记录PhysX tensor；截图保持段含额外渲染步反馈',
            'geometry':'全部可见三角网格；不使用凸包代替外壳'}
        (directory/'clearance.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
    return results


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    result=audit(args.directory)
    assert all(x['passed'] for x in result.values()),'几何检查未通过，保留失败证据'
