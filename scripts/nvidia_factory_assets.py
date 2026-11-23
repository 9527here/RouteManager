"""独立USD环境中准备NVIDIA轻量厂房模块；不启动Kit或第二个仿真。"""
import hashlib
import json
import os
from pathlib import Path
import sys
import urllib.parse
import urllib.request

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT/'outputs/view_randomization/nvidia_factories'
ASSETS = CACHE/'assets'


def controller_python():
    path = Path(os.environ.get('SIMSCENE_PYTHON', str(Path.home()/'simscene/.controller-venv/bin/python')))
    if not path.is_file():raise RuntimeError('请设置SIMSCENE_PYTHON为独立SimScene/USD解释器')
    return str(path)


def fetch():
    from scripts.nvidia_asset_cache import fetch as prepare_assets
    return prepare_assets()


def layout(scene_id,seed=0,parts=None):
    """同一种场景也按种子选择官方资产组合；所有布置均为视觉工程配置。"""
    rng=np.random.default_rng(np.random.SeedSequence([int(seed),int(hashlib.sha256(scene_id.encode()).hexdigest()[:8],16)]))
    rows=[];parts=parts or {}
    def add(name,position,yaw=0.,**meta):
        rows.append({'part':name if name.endswith('.usd') else name+'.usd','position':list(position),'yaw_deg':float(yaw),**meta})
    def choose(names):
        pool=sorted(n for n in names if not parts or n in parts)
        return str(rng.choice(pool)) if pool else None
    lower='SM_WallA_6M.usd'
    if parts and scene_id=='nv_service':lower='SM_WallB_6M.usd'
    lower_height=float(np.ptp(np.asarray(parts[lower]['bounds']),axis=0)[2]) if parts else 3.1
    for side,x in (('left',-5.),('right',5.)):
        for section,y in enumerate((-3.,3.)):
            group='wall_'+side+'_'+str(section)
            add(lower,(x,y,0),id=group+'/lower',assembly=group,role='shell')
            add('SM_WallB_6M',(x,y,lower_height),id=group+'/upper',assembly=group,role='shell')
    for end,y in (('back',6.),('front',-6.)):
        for section,x in enumerate((-3.,3.)):
            group='wall_'+end+'_'+str(section)
            add(lower,(x,y,0),90.,id=group+'/lower',assembly=group,role='shell')
            add('SM_WallB_6M',(x,y,lower_height),90.,id=group+'/upper',assembly=group,role='shell')
    for x in (-5.,5.):
        for y in (-6.,6.):add('SM_PillarA_9M',(x,y,0),role='shell')
    for y in (-3.,3.):add('SM_BeamA_9M',(0,y,6.),role='shell')
    containers=['SM_CardBoxA_02.usd']
    if parts:
        containers=[n for n in parts if ('CardBox' in n or 'CratePlastic' in n) and np.ptp(np.asarray(parts[n]['bounds']),axis=0)[0]<=1.05 and np.ptp(np.asarray(parts[n]['bounds']),axis=0)[1]<=.9]
    if scene_id=='nv_warehouse':
        for rack,(x,y) in enumerate(((-3.,3.4),(3.,3.4))):
            if parts:x+=float(rng.uniform(-.12,.12));y+=float(rng.uniform(-.15,.15))
            start=len(rows);group='rack_'+str(rack)
            for side,dx in enumerate((-2.,2.)):
                add('SM_RackFrame_03',(x+dx,y,0),id=group+'/frame_'+str(side))
            for level in range(3):
                shelf=group+'/shelf_'+str(level)
                add('SM_RackShelf_01',(x,y,0),id=shelf,rack_level=level)
                for box,dx in enumerate((-1.25,0.,1.25)):
                    add(choose(containers),(x+dx,y,0),id=group+'/box_'+str(level)+'_'+str(box),support=shelf)
            for row in rows[start:]:row.update(assembly=group,role='equipment')
    elif parts:
        carts=['SM_PushcartA_02.usd','dolly.usd','pallet_holder.usd']
        pallets=['SM_PaletteA_01.usd','SM_PaletteA_02.usd']
        crates=['SM_CratePlastic_A_01.usd','SM_CratePlastic_A_02.usd','SM_CratePlastic_B_01.usd','SM_CratePlastic_C_01.usd']
        conveyors=['ConveyorBelt_A05.usd','ConveyorBelt_A06.usd','ConveyorBelt_A20.usd']
        recipes={
            'nv_workshop':[(('packing_table.usd',),(-3.,3.8)),(carts,(3.2,3.4)),(pallets,(0.,4.9))],
            'nv_sorting':[(conveyors,(-2.8,3.6)),(carts,(3.,3.5)),(crates,(0.,5.))],
            'nv_packing':[(('packing_table.usd',),(-3.,3.4)),(pallets,(3.,3.8)),(carts,(0.,4.9))],
            'nv_logistics':[(pallets,(-3.,3.5)),(carts,(3.,3.5)),(crates,(0.,4.8)),(pallets,(-3.6,.8))],
            'nv_service':[(('packing_table.usd',),(-3.,3.5)),(carts,(3.,3.5)),(('SM_FireExtinguisher_02.usd',),(3.7,4.7))]}
        for index,(pool,position) in enumerate(recipes.get(scene_id,[])):
            name=choose(pool)
            if not name:continue
            yaw=float(rng.choice([0.,90.,180.,270.]))
            add(name,(position[0]+float(rng.uniform(-.22,.22)),position[1]+float(rng.uniform(-.22,.22)),0),yaw,id='equipment_'+str(index),assembly='equipment_'+str(index),role='equipment')
    # 壁挂器件与所在墙体同组，剔除墙时不会留下悬空的电箱/线缆/标牌。
    if parts:
        pool=['SM_FuseBox_01.usd','SM_FuseBox_04.usd','SM_WallWire_02.usd','SM_WallWire_03.usd','SM_WallWire_06.usd','SM_WallWire_07.usd','SM_SignA_02.usd','SM_SignB_02.usd','SM_SignB_11.usd']
        for side in (-1.,1.):
            for slot,y in enumerate((1.6,4.4)):
                name=choose(pool[:2] if scene_id=='nv_service' and slot==0 else pool)
                if not name:continue
                dims=np.ptp(np.asarray(parts[name]['bounds']),axis=0)
                if dims[2]<.025:continue
                thin=int(np.argmin(dims[:2]));depth=float(dims[thin]);wall_depth=float(np.ptp(np.asarray(parts[lower]['bounds']),axis=0)[0])
                x=side*(5.-wall_depth/2-depth/2-.002)
                group='wall_'+('left' if side<0 else 'right')+'_1'
                add(name,(x,y,1.1 if dims[2]<1.4 else .15),90. if thin==1 else 0.,id=group+'/decoration_'+str(slot),assembly=group,role='shell',placement='wall_mounted')
    return rows


def module_matrix(row,bounds):
    lower,upper=np.asarray(bounds,dtype=float);center=(lower+upper)/2
    anchor=np.array([center[0],center[1],lower[2]])
    a=np.radians(row['yaw_deg']);c,s=np.cos(a),np.sin(a)
    rotation=np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])
    matrix=np.eye(4);matrix[:3,:3]=rotation;matrix[3,:3]=np.asarray(row['position'])-anchor@rotation
    corners=np.array([[x,y,z] for x in (lower[0],upper[0]) for y in (lower[1],upper[1]) for z in (lower[2],upper[2])])
    moved=corners@rotation+matrix[3,:3]
    return matrix,moved.min(0),moved.max(0)


def surface_height(triangles,xy):
    """向下查询箱底采样点的实际三角面，避免用层板边框最高点造成悬空。"""
    triangles=np.asarray(triangles,dtype=float);xy=np.asarray(xy,dtype=float)
    a,b,c=triangles[:,0],triangles[:,1],triangles[:,2]
    v,w=b-a,c-a;det=v[:,0]*w[:,1]-v[:,1]*w[:,0]
    valid=np.abs(det)>1e-12;heights=[]
    for point in xy:
        d=point-a[:,:2]
        u=np.divide(d[:,0]*w[:,1]-d[:,1]*w[:,0],det,out=np.zeros(len(det)),where=valid)
        t=np.divide(v[:,0]*d[:,1]-v[:,1]*d[:,0],det,out=np.zeros(len(det)),where=valid)
        hit=valid & (u>=-1e-8) & (t>=-1e-8) & (u+t<=1.+1e-8)
        if not hit.any():raise ValueError('箱底超出实际层板支撑面')
        heights.append(float(np.max((a[:,2]+u*v[:,2]+t*w[:,2])[hit])))
    return max(heights)


def camera_layout_frame(camera,protected):
    box=next((b for b in protected if b['path']=='robot_background_exclusion'),None)
    anchor=(np.asarray(box['min'])[:2]+np.asarray(box['max'])[:2])/2 if box else np.zeros(2)
    direction=-np.asarray(camera['world_matrix'])[2,:2]
    if np.linalg.norm(direction)<1e-8:direction=np.array([0.,1.])
    angle=np.arctan2(direction[1],direction[0])-np.pi/2
    c,s=np.cos(angle),np.sin(angle)
    return anchor,np.array([[c,s],[-s,c]]),float(np.degrees(angle))


def resolve_layout(scene_id,parts,seed=0,camera=None,protected=()):
    from pxr import Usd,UsdGeom
    rows=layout(scene_id,seed,parts);by_id={row['id']:row for row in rows if 'id' in row}
    if camera:
        anchor,rotation,yaw=camera_layout_frame(camera,protected)
        for row in rows:
            if row.get('role')=='equipment':
                row['position'][:2]=(np.asarray(row['position'][:2])@rotation+anchor).tolist()
                row['yaw_deg']+=yaw
                row['placement_frame']='capture_camera_about_robot'
    frame=np.asarray(parts['SM_RackFrame_03.usd']['bounds']);shelf=np.asarray(parts['SM_RackShelf_01.usd']['bounds'])
    frame_height=frame[1,2]-frame[0,2];shelf_height=shelf[1,2]-shelf[0,2]
    # 0.1m仅为背景布置的上下留量；层间距/支撑高度由实际资产尺寸决定。
    levels=np.linspace(.1,frame_height-shelf_height-.1,3)
    for row in rows:
        if 'rack_level' in row:row['position'][2]=float(levels[row['rack_level']])
    source=Usd.Stage.Open(parts['SM_RackShelf_01.usd']['path']);cache=UsdGeom.XformCache();triangles=[]
    for prim in source.Traverse():
        if not prim.IsA(UsdGeom.Mesh):continue
        mesh=UsdGeom.Mesh(prim);points=np.asarray(mesh.GetPointsAttr().Get())
        world=np.c_[points,np.ones(len(points))]@np.array(cache.GetLocalToWorldTransform(prim))
        indices=np.asarray(mesh.GetFaceVertexIndicesAttr().Get());offset=0
        for count in mesh.GetFaceVertexCountsAttr().Get():
            face=indices[offset:offset+count];offset+=count
            for i in range(1,count-1):triangles.append(world[[face[0],face[i],face[i+1]],:3])
    triangles=np.asarray(triangles)
    for row in rows:
        if 'support' not in row:continue
        box=np.asarray(parts[row['part']]['bounds']);half=(box[1,:2]-box[0,:2])/2
        support=by_id[row['support']];matrix,_,_=module_matrix(support,shelf)
        vertices=triangles.reshape(-1,3);moved=(np.c_[vertices,np.ones(len(vertices))]@matrix)[:,:3].reshape(-1,3,3)
        center=(box[0,:2]+box[1,:2])/2
        footprint=np.array([[center[0]+dx,center[1]+dy,box[0,2],1.] for dx in (-half[0],0.,half[0]) for dy in (-half[1],0.,half[1])])
        xy=(footprint@module_matrix(row,box)[0])[:,:2]
        try:
            row['position'][2]=surface_height(moved,xy)
            row['placement']='on_measured_shelf_surface'
        except ValueError:
            row['support_invalid']=True
    return rows


def select_assemblies(candidates):
    """支架、层板、箱子共同通过筛选，不能剔掉支撑却留下箱子。"""
    groups={}
    for item in candidates:groups.setdefault(item['row'].get('assembly','part_'+str(item['index'])),[]).append(item)
    selected=set();occupied=[]
    for members in groups.values():
        if any(item['visible'] for item in members) and not any(item['overlap'] or item['blocks'] or item['row'].get('support_invalid') for item in members):
            if any(item['row'].get('role')!='shell' for item in members) and all('lo' in item and 'hi' in item for item in members):
                lo=np.min([item['lo'] for item in members],axis=0);hi=np.max([item['hi'] for item in members],axis=0)
                if any(np.all(hi+.03>=a) and np.all(b+.03>=lo) for a,b in occupied):continue
                occupied.append((lo,hi))
            selected.update(item['index'] for item in members)
    return selected


def plan_visible_assemblies(rows,parts,camera,protected,seed):
    """将整件设备在采集视野内重试摆位，保持支撑关系并避开任务区与其它设备。"""
    from scripts.view_randomization import ray_box_distances
    vp=np.linalg.inv(np.asarray(camera['world_matrix']))@np.asarray(camera['projection_matrix'])
    origin=np.asarray(camera['world_matrix'])[3,:3]
    anchor,frame,yaw=camera_layout_frame(camera,protected)
    def visible(lo,hi):
        corners=np.array([[x,y,z,1.] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])]);clip=corners@vp
        return not any(np.all(clip[:,axis]*sign>clip[:,3]) for axis in range(3) for sign in (-1.,1.))
    occludable=[b for b in protected if visible(b['min'],b['max'])]
    def candidate(index,row):
        part=parts[row['part']];matrix,lo,hi=module_matrix(row,part['bounds'])
        overlap=any(np.all(hi+.12>=b['min']) and np.all(np.asarray(b['max'])+.12>=lo) for b in protected)
        if row.get('role')=='equipment':overlap=overlap or bool(np.any(lo[:2]<[-4.75,-5.75]) or np.any(hi[:2]>[4.75,5.75]))
        blocks=False
        for b in occludable:
            target=(np.asarray(b['min'])+b['max'])/2;ray=target-origin;distance=np.linalg.norm(ray)
            if distance>1e-8 and ray_box_distances(origin,ray/distance,lo,hi)<distance-.1:blocks=True;break
        return {'index':index,'row':row,'part':part,'matrix':matrix,'lo':lo,'hi':hi,'visible':visible(lo,hi),'overlap':overlap,'blocks':blocks}
    groups={}
    for index,row in enumerate(rows):groups.setdefault(row.get('assembly','part_'+str(index)),[]).append((index,row))
    result=[];occupied=[]
    for name,members in groups.items():
        solid=any(row.get('role')=='equipment' for _,row in members)
        initial=[candidate(index,row) for index,row in members]
        if not solid:result.extend(initial);continue
        center=(np.min([v['lo'] for v in initial],axis=0)+np.max([v['hi'] for v in initial],axis=0))/2
        rng=np.random.default_rng(np.random.SeedSequence([int(seed),int(hashlib.sha256(name.encode()).hexdigest()[:8],16)]))
        cells=[np.array([x,d])@frame+anchor for d in (3.,3.6,4.2) for x in (-3.,0.,3.)]
        rng.shuffle(cells)
        angles=[0.,90.,180.,270.,-members[0][1]['yaw_deg'],90.-members[0][1]['yaw_deg']]
        trials=[(center[:2],0.)]+[(cell,angle) for cell in cells for angle in angles]
        chosen=None
        for trial,(cell,angle) in enumerate(trials):
            a=np.radians(angle);c,s=np.cos(a),np.sin(a);rotation=np.array([[c,s],[-s,c]])
            test=[]
            for index,row in members:
                changed={**row,'position':list(row['position'])}
                changed['position'][:2]=((np.asarray(row['position'][:2])-center[:2])@rotation+cell).tolist()
                changed['yaw_deg']+=float(angle);changed['placement_trial']=trial
                test.append(candidate(index,changed))
            if (not any(v['visible'] for v in test) or any(v['overlap'] or v['blocks'] or v['row'].get('support_invalid') for v in test)):continue
            lo=np.min([v['lo'] for v in test],axis=0);hi=np.max([v['hi'] for v in test],axis=0)
            if any(np.all(hi+.03>=p) and np.all(q+.03>=lo) for p,q in occupied):continue
            occupied.append((lo,hi));chosen=test;break
        if chosen is None:
            for value in initial:value['overlap']=True
            chosen=initial
        result.extend(chosen)
    return sorted(result,key=lambda value:value['index'])


def prepare(request_path):
    from pxr import Usd,UsdGeom,Gf
    from scripts.factory_backgrounds import sha256,CODE_SHA256
    from scripts.view_randomization import ray_box_distances
    request_path=Path(request_path);request=json.loads(request_path.read_text())
    identity={**request,'source_sha256':sha256(request['source']),'implementation_sha256':CODE_SHA256,
              'compiler_sha256':sha256(Path(__file__))}
    geometry={k:v for k,v in identity.items() if k!='runtime'}
    digest=hashlib.sha256(json.dumps(geometry,sort_keys=True).encode()).hexdigest()
    directory=CACHE/digest;directory.mkdir(parents=True,exist_ok=True);plan_path=directory/'plan.json'
    if plan_path.exists():
        plan=json.loads(plan_path.read_text())
        if sha256(plan['scene_path'])==plan['scene_sha256']:
            plan.update(identity);(request_path.parent/'result.json').write_text(json.dumps(plan,ensure_ascii=False));return plan
        raise RuntimeError('背景缓存身份变化，请重新准备缓存')
    assets=json.loads(Path(request['source']).read_text())
    scene=directory/'background.usdc'
    stage=Usd.Stage.CreateInMemory();root=UsdGeom.Xform.Define(stage,'/Factory');stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z')
    checked=set()
    for name,part in assets['parts'].items():
        if sha256(part['path'])!=part['sha256']:raise RuntimeError('NVIDIA模块缓存变化，请重新fetch')
    rows=resolve_layout(request['scene']['id'],assets['parts'],request.get('seed',0),request['camera'],request['protected'])
    candidates=plan_visible_assemblies(rows,assets['parts'],request['camera'],request['protected'],request.get('seed',0))
    kept=[];skipped=[]
    selected=select_assemblies(candidates)
    for item in candidates:
        index,row,part,matrix,lo,hi=(item[k] for k in ('index','row','part','matrix','lo','hi'))
        if index not in selected:
            skipped.append({'part':row['part'],'assembly':row.get('assembly'),'reason':'整组货架未通过支撑/作业区/视野筛选' if row.get('assembly') else '视野外或遮挡作业区'});continue
        path='/Factory/part_'+str(index);xf=UsdGeom.Xform.Define(stage,path)
        # 资产根保留单位/轴向归一化变换，摆位只写外层，避免覆盖或重复xformOp。
        stage.DefinePrim(path+'/Asset','Xform').GetReferences().AddReference(part['path'],part['root'])
        xf.AddTransformOp().Set(Gf.Matrix4d(*matrix.reshape(-1).tolist()))
        kept.append({**row,'path':path,'world_matrix':matrix.tolist(),'bounds':[lo.tolist(),hi.tolist()],
                     'source_url':part['source_url'],'source_sha256':part['source_sha256']})
    if not kept:raise ValueError('当前相机没有可见且不遮挡作业区的工厂模块，请调整采集视角')
    temporary=directory/'background.pending.usdc';stage.GetRootLayer().Export(str(temporary));temporary.replace(scene)
    plan={**identity,'scene_path':str(scene),'scene_sha256':sha256(scene),'parts':kept,'skipped':skipped,
          'asset_pool_count':len(assets['parts']),'used_asset_types':sorted({r['part'] for r in kept}),'layout_seed':request.get('seed',0),'physics_added':False,'source_type':'nvidia_mesh_modules','scan_lighting':False,'material_note':assets['material_note']}
    plan_path.write_text(json.dumps(plan,ensure_ascii=False,indent=2))
    (request_path.parent/'result.json').write_text(json.dumps(plan,ensure_ascii=False));return plan


if __name__=='__main__':
    sys.path.insert(0,str(ROOT))
    if len(sys.argv)==2 and sys.argv[1]=='fetch':
        result=fetch();print(json.dumps({'parts':len(result['parts']),'textures':len(result['textures'])}))
    elif len(sys.argv)==3 and sys.argv[1]=='prepare':prepare(sys.argv[2])
