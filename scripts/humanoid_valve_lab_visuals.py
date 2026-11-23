"""批采启动前准备独立视觉域；机器人/阀门/物理层不参与随机化。"""
import hashlib
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
EYE=(1.05,-2.65,1.85)
TARGET=(-.2,-.95,.9)
FAR=12.


def configurations(seed,count):
    from scripts.factory_backgrounds import catalog
    from scripts.view_randomization import sample_ceiling_lights,sample_floor_material
    rng=np.random.default_rng(np.random.SeedSequence([int(seed),541]))
    scenes=sorted(catalog(),key=lambda r:r['id']);rng.shuffle(scenes)
    floors=np.array(['concrete','epoxy','tiles','marked']);rng.shuffle(floors)
    rows=[]
    for i in range(count):
        child=int(np.random.SeedSequence([int(seed),i,719]).generate_state(1)[0])
        light_rng=np.random.default_rng(np.random.SeedSequence([child,312]))
        lights=sample_ceiling_lights(child)
        for light in lights:
            dx,dy=light_rng.uniform(-.16,.16,2)
            light['direction_local']=(np.array([dx,dy,-1.])/np.linalg.norm([dx,dy,-1.])).tolist()
            light['direction_world']=list(light['direction_local'])
        rows.append({'env_id':i,'seed':child,'master_seed':int(seed),'scene':scenes[i%len(scenes)],
            'floor':sample_floor_material(child,'lab_floor',str(floors[i%4])),
            'lights':lights,'physics_randomized':False,'robot_randomized':False,'valve_randomized':False,
            'sampling':'按主种子分层选择场景/地坪，环境子种子独立控制布局/纹理/顶部灯位置方向亮度色温'})
    return rows


def prepare(asset,output,seed,count):
    from pxr import Usd,UsdGeom,Gf
    from scripts.nvidia_factory_assets import prepare as prepare_factory
    from scripts.view_randomization import _texture
    directory=Path(output);directory.mkdir(parents=True,exist_ok=True)
    stage=Usd.Stage.Open(str(asset));cache=UsdGeom.BBoxCache(0,['default','render','proxy'],False,True)
    boxes=[]
    for name,label in [('Robot','robot_background_exclusion'),('ValveStation','valve_task_exclusion')]:
        box=cache.ComputeWorldBound(stage.GetPrimAtPath('/Workcell/'+name)).ComputeAlignedRange()
        lo=np.asarray(box.GetMin())-np.array([.4,.4,.1]);hi=np.asarray(box.GetMax())+np.array([.4,.4,.3])
        boxes.append({'path':label,'min':lo.tolist(),'max':hi.tolist()})
    camera_stage=Usd.Stage.CreateInMemory();camera=UsdGeom.Camera.Define(camera_stage,'/Camera')
    matrix=Gf.Matrix4d().SetLookAt(Gf.Vec3d(*EYE),Gf.Vec3d(*TARGET),Gf.Vec3d(0,0,1)).GetInverse()
    camera.AddTransformOp().Set(matrix);camera.CreateFocalLengthAttr(18.)
    camera.CreateHorizontalApertureAttr(20.955);camera.CreateVerticalApertureAttr(20.955*3/4)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.05,FAR))
    view={'world_matrix':np.asarray(matrix).tolist(),'projection_matrix':np.asarray(camera.GetCamera(0).frustum.ComputeProjectionMatrix()).tolist()}
    rows=configurations(seed,count)
    for row in rows:
        local=directory/f'env_{row["env_id"]}';local.mkdir(exist_ok=True)
        request={'source':str(ROOT/'outputs/view_randomization/nvidia_factories/assets/manifest.json'),
            'scene':row['scene'],'seed':row['seed'],'camera':view,'protected':boxes,
            'policy':{'clearance_m':.12,'source_type':'nvidia_mesh_modules','lab_visual_only':True}}
        path=local/'request.json';path.write_text(json.dumps(request,ensure_ascii=False))
        row['background']=prepare_factory(path)
        texture,digest=_texture(row['seed'],row['floor'])
        row['floor'].update(texture=str(texture),texture_sha256=digest)
    result={'schema':'humanoid_valve_visuals_v1','master_seed':int(seed),'environments':rows,
        'implementation_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'protected_local_bounds':boxes,'generation_timing':'prestartup',
        'physical_state_randomization':False}
    (directory/'visuals.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    return result


def _workcell_signature(stage,root):
    from pxr import Usd
    records=[]
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        records.append((str(prim.GetPath()),str(prim.GetTypeName()),list(prim.GetAppliedSchemas()),
            [(a.GetName(),str(a.Get())) for a in prim.GetAttributes()],
            [(r.GetName(),list(map(str,r.GetTargets()))) for r in prim.GetRelationships()]))
    return hashlib.sha256(json.dumps(records,sort_keys=True).encode()).hexdigest()


def attach(stage,origins,spec):
    from pxr import Gf,Sdf,UsdGeom,UsdShade,UsdLux,Usd
    signatures=[_workcell_signature(stage,f'/World/envs/env_{i}/Workcell') for i in range(len(origins))]
    for row,origin in zip(spec['environments'],origins):
        env=f'/World/envs/env_{row["env_id"]}'
        root=env+'/Visuals';UsdGeom.Xform.Define(stage,root)
        # env父层已有origin，方案坐标保持局部值；不能再加一次环境平移。
        background=UsdGeom.Xform.Define(stage,root+'/Background')
        background.GetPrim().GetReferences().AddReference(row['background']['scene_path'],'/Factory')
        floor=UsdGeom.Mesh.Define(stage,root+'/Floor')
        floor.CreatePointsAttr([Gf.Vec3f(x,y,.002) for x,y in [(-7,-7),(7,-7),(7,7),(-7,7)]])
        floor.CreateFaceVertexCountsAttr([4]);floor.CreateFaceVertexIndicesAttr([0,1,2,3])
        floor.CreateSubdivisionSchemeAttr('none');floor.CreateNormalsAttr([Gf.Vec3f(0,0,1)]*4)
        scale=14./row['floor']['pattern_scale_m']
        UsdGeom.PrimvarsAPI(floor).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'faceVarying').Set(
            [Gf.Vec2f(0,0),Gf.Vec2f(scale,0),Gf.Vec2f(scale,scale),Gf.Vec2f(0,scale)])
        material=UsdShade.Material.Define(stage,root+'/FloorMaterial')
        shader=UsdShade.Shader.Define(stage,root+'/FloorMaterial/Surface');shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(row['floor']['roughness'])
        reader=UsdShade.Shader.Define(stage,root+'/FloorMaterial/ST');reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
        texture=UsdShade.Shader.Define(stage,root+'/FloorMaterial/Texture');texture.CreateIdAttr('UsdUVTexture')
        texture.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(row['floor']['texture']))
        texture.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB')
        texture.CreateInput('wrapS',Sdf.ValueTypeNames.Token).Set('repeat');texture.CreateInput('wrapT',Sdf.ValueTypeNames.Token).Set('repeat')
        texture.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(),'result')
        shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(texture.ConnectableAPI(),'rgb')
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
        UsdShade.MaterialBindingAPI.Apply(floor.GetPrim()).Bind(material)
        for j,item in enumerate(row['lights']):
            light=UsdLux.RectLight.Define(stage,root+f'/Ceiling_{j}')
            light.CreateIntensityAttr(item['intensity']);light.CreateWidthAttr(item['width_m']);light.CreateHeightAttr(item['height_m'])
            light.CreateEnableColorTemperatureAttr(True);light.CreateColorTemperatureAttr(item['temperature'])
            eye=np.array(item['position_m']);direction=np.array(item['direction_local'])
            transform=Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*(eye+direction)),Gf.Vec3d(0,1,0)).GetInverse()
            UsdGeom.Xformable(light).AddTransformOp().Set(transform)
            api=UsdLux.LightAPI(light.GetPrim())
            for collection in (api.GetLightLinkCollectionAPI(),api.GetShadowLinkCollectionAPI()):
                collection.CreateIncludeRootAttr(False);collection.CreateIncludesRel().SetTargets([Sdf.Path(env)])
        actual=[];cache=UsdGeom.XformCache()
        for j,item in enumerate(row['lights']):
            prim=stage.GetPrimAtPath(root+f'/Ceiling_{j}');matrix=np.asarray(cache.GetLocalToWorldTransform(prim))
            position=matrix[3,:3];direction=-matrix[2,:3]/np.linalg.norm(matrix[2,:3])
            if not np.allclose(position,np.asarray(origin)+item['position_m'],atol=1e-6,rtol=0):
                raise RuntimeError('顶部灯环境原点偏移不正确')
            if not np.allclose(direction,item['direction_local'],atol=1e-6,rtol=0):raise RuntimeError('顶部灯方向不正确')
            actual.append({'path':str(prim.GetPath()),'position_world':position.tolist(),'direction_world':direction.tolist(),
                'intensity':float(prim.GetAttribute('inputs:intensity').Get()),
                'temperature_kelvin':float(prim.GetAttribute('inputs:colorTemperature').Get()),
                'includes':list(map(str,UsdLux.LightAPI(prim).GetLightLinkCollectionAPI().GetIncludesRel().GetTargets()))})
        row['applied_lights']=actual
        # 整个视觉子树须无物理API；NVIDIA缓存若变成可操作资产要明确拒绝。
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
            if any(s.startswith(('Physics','Physx','Newton')) for s in prim.GetAppliedSchemas()):
                raise RuntimeError('视觉随机化包含物理API：'+str(prim.GetPath()))
    after=[_workcell_signature(stage,f'/World/envs/env_{i}/Workcell') for i in range(len(origins))]
    if signatures!=after:raise RuntimeError('视觉随机化改变了机器人/阀门资产')
    surface=stage.GetPrimAtPath('/World/ground_plane/Surface')
    if surface:UsdGeom.Imageable(surface).MakeInvisible()
    return {**spec,'workcell_signatures_before':signatures,'workcell_signatures_after':after,
        'light_linking':'每盏顶部灯及其阴影只包含当前环境根','physical_api_added':False}
