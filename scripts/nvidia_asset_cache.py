"""缓存NVIDIA资产的本地USD/基础色依赖，统一单位并去除物理和控制器。"""
import hashlib
import json
from pathlib import Path
import urllib.parse
import urllib.request

ROOT=Path(__file__).resolve().parents[1]
ASSETS=ROOT/'outputs/view_randomization/nvidia_factories/assets'
TEXTURE_INPUTS=('AlbedoTexture','diffuse_texture','base_color_texture','basecolor_texture')


def fetch(spec_path=None, output=None):
    from pxr import Sdf,Usd,UsdGeom,UsdShade,UsdLux,UsdPhysics,Gf
    import numpy as np
    from concurrent.futures import ThreadPoolExecutor
    from scripts.factory_backgrounds import sha256
    spec_path=Path(spec_path or ROOT/'assets/backgrounds/factories.json')
    cache=Path(output or ASSETS)
    spec=json.loads(spec_path.read_text())
    version=hashlib.sha256((sha256(Path(__file__))+sha256(spec_path)).encode()).hexdigest()[:16]
    build=cache/('build_'+version);build.mkdir(parents=True,exist_ok=True)
    raw=cache/'raw';raw.mkdir(exist_ok=True)
    packages=raw/'packages';packages.mkdir(exist_ok=True)
    textures=cache/'textures';textures.mkdir(exist_ok=True)
    roots={name:spec['base_url']+name for name in spec['parts']}
    roots.update({row['name']:row['url'] for row in spec.get('extra_parts',[])})
    extras={row['name']:row for row in spec.get('extra_parts',[])}
    def download(url,path):
        if not path.exists():
            url=urllib.parse.quote(url,safe=':/%?=&')
            with urllib.request.urlopen(url,timeout=60) as response:data=response.read()
            tmp=path.with_suffix(path.suffix+'.tmp');tmp.write_bytes(data);tmp.replace(path)
        return path
    with ThreadPoolExecutor(max_workers=4) as pool:list(pool.map(lambda item:download(item[1],raw/item[0]),roots.items()))
    for name,expected in spec.get('source_sha256',{}).items():
        if sha256(raw/name)!=expected:
            raise ValueError('NVIDIA 源文件与登记版本不一致：'+name)
    resolved={};images={};dependencies={}
    def layer(url,root_name=None):
        if url in resolved:return resolved[url]
        tag=hashlib.sha256(url.encode()).hexdigest()[:20]
        source=raw/root_name if root_name else packages/(tag+'_'+Path(urllib.parse.unquote(urllib.parse.urlsplit(url).path)).name)
        download(url,source);target=build/(tag+'.usd');resolved[url]=str(target)
        dependencies[url]={'path':str(source),'sha256':sha256(source)}
        original=Sdf.Layer.FindOrOpen(str(source));copy=Sdf.Layer.CreateAnonymous();copy.TransferContent(original)
        copy.subLayerPaths=[layer(urllib.parse.urljoin(url,p)) for p in copy.subLayerPaths]
        paths=[];copy.Traverse('/',lambda path:paths.append(path))
        for path in paths:
            obj=copy.GetObjectAtPath(path)
            if isinstance(obj,Sdf.PrimSpec):
                for editor,kind in ((obj.referenceList,'reference'),(obj.payloadList,'payload')):
                    values=list(editor.GetAddedOrExplicitItems())
                    if not values:continue
                    result=[]
                    for value in values:
                        if not value.assetPath:result.append(value);continue
                        # 纯物理材质不会进入背景，不为它下载或带入物理层。
                        if Path(value.assetPath).name=='physics_material.usd':continue
                        local=layer(urllib.parse.urljoin(url,value.assetPath))
                        result.append(Sdf.Reference(local,value.primPath,value.layerOffset,value.customData) if kind=='reference' else Sdf.Payload(local,value.primPath,value.layerOffset))
                    editor.ClearEdits();editor.explicitItems=result
            elif isinstance(obj,Sdf.AttributeSpec) and obj.name.startswith('inputs:') and obj.name[7:] in TEXTURE_INPUTS:
                value=obj.default
                if isinstance(value,Sdf.AssetPath) and value.path:
                    image_url=urllib.parse.urljoin(url,value.path)
                    local=textures/(hashlib.sha256(image_url.encode()).hexdigest()[:16]+'_'+Path(value.path).name)
                    download(image_url,local);images[image_url]=local;obj.default=Sdf.AssetPath(str(local))
        copy.Export(str(target));return str(target)
    rows={}
    def shader_value(sh,names,default):
        for name in names:
            inp=sh.GetInput(name)
            if inp and inp.Get() is not None:return inp.Get()
        return default
    for name,url in roots.items():
        print('准备 '+name,flush=True)
        source=layer(url,name);original=Usd.Stage.Open(source);default=original.GetDefaultPrim()
        override=extras.get(name,{}).get('meters_per_unit')
        if not default or (not original.HasAuthoredMetadata('metersPerUnit') and override is None) or not original.HasAuthoredMetadata('upAxis'):
            raise ValueError('资产缺少明确的defaultPrim/单位/轴向：'+name)
        scale=override if override is not None else UsdGeom.GetStageMetersPerUnit(original);up=UsdGeom.GetStageUpAxis(original)
        normal=Usd.Stage.CreateInMemory();root=UsdGeom.Xform.Define(normal,'/Root');normal.SetDefaultPrim(root.GetPrim())
        UsdGeom.SetStageMetersPerUnit(normal,1.);UsdGeom.SetStageUpAxis(normal,'Z')
        matrix=Gf.Matrix4d().SetScale(Gf.Vec3d(scale))
        if up=='Y':matrix*=Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1,0,0),90.))
        elif up!='Z':raise ValueError('不支持的资产upAxis：'+str(up))
        root.AddTransformOp().Set(matrix)
        normal.DefinePrim('/Root/Asset','Xform').GetReferences().AddReference(source,str(default.GetPath()))
        pending=[normal.GetDefaultPrim()]
        while pending:
            prim=pending.pop()
            if prim.IsInstanceable():prim.SetInstanceable(False)
            pending.extend(prim.GetChildren())
        stage=Usd.Stage.Open(normal.Flatten())
        # 背景冻结初始几何，不能带入Conveyor动作图、刚体、相机或灯光。
        remove=[]
        for prim in stage.Traverse():
            if (prim.IsA(UsdPhysics.Joint) or prim.IsA(UsdPhysics.Scene) or prim.IsA(UsdGeom.Camera)
                    or prim.HasAPI(UsdLux.LightAPI) or prim.GetTypeName().startswith(('OmniGraph','RenderProduct','RenderSettings'))):remove.append(prim.GetPath())
        for path in sorted(remove,key=lambda p:len(str(p)),reverse=True):stage.RemovePrim(path)
        material_info=[]
        for prim in [p for p in stage.Traverse() if p.IsA(UsdShade.Material)]:
            shaders=[UsdShade.Shader(p) for p in prim.GetChildren() if p.IsA(UsdShade.Shader)]
            sh=next((s for s in shaders if any(s.GetInput(k) for k in TEXTURE_INPUTS)),shaders[0] if shaders else None)
            texture=shader_value(sh,TEXTURE_INPUTS,None) if sh else None
            default_color=Gf.Vec3f(1.) if texture and texture.path else Gf.Vec3f(.55)
            color=shader_value(sh,('diffuse_tint','diffuse_color_constant','diffuseColor','AlbedoTint','base_color'),default_color) if sh else default_color
            rough=shader_value(sh,('reflection_roughness_constant','roughness_constant','Roughness'),.65) if sh else .65
            metal=shader_value(sh,('metallic_constant','metallic'),0.) if sh else 0.
            uv_scale=shader_value(sh,('texture_scale',),Gf.Vec2f(1.)) if sh else Gf.Vec2f(1.)
            for child in list(prim.GetChildren()):stage.RemovePrim(child.GetPath())
            for prop in list(prim.GetProperties()):
                if prop.GetName().startswith(('outputs:','inputs:')):prim.RemoveProperty(prop.GetName())
            surface=UsdShade.Shader.Define(stage,str(prim.GetPath())+'/PreviewSurface');surface.CreateIdAttr('UsdPreviewSurface')
            surface.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            surface.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(float(np.clip(rough,.15,.95)))
            surface.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(float(metal))
            surface.CreateOutput('surface',Sdf.ValueTypeNames.Token)
            UsdShade.Material(prim).CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(),'surface')
            if texture and texture.path:
                file=Path(texture.path)
                if not file.is_file():raise ValueError('基础色贴图未解析：'+str(file))
                tex=UsdShade.Shader.Define(stage,str(prim.GetPath())+'/Albedo');tex.CreateIdAttr('UsdUVTexture')
                tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(str(file));tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB')
                tex.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*color,1.))
                for axis in ('S','T'):tex.CreateInput('wrap'+axis,Sdf.ValueTypeNames.Token).Set('repeat')
                tex.CreateOutput('rgb',Sdf.ValueTypeNames.Float3);tex.CreateOutput('a',Sdf.ValueTypeNames.Float)
                uv=UsdShade.Shader.Define(stage,str(prim.GetPath())+'/UV');uv.CreateIdAttr('UsdPrimvarReader_float2')
                uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');uv.CreateOutput('result',Sdf.ValueTypeNames.Float2)
                transform=UsdShade.Shader.Define(stage,str(prim.GetPath())+'/Tiling');transform.CreateIdAttr('UsdTransform2d')
                transform.CreateInput('in',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result')
                transform.CreateInput('scale',Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*uv_scale));transform.CreateOutput('result',Sdf.ValueTypeNames.Float2)
                tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(transform.ConnectableAPI(),'result')
                surface.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(),'rgb')
                surface.CreateInput('opacity',Sdf.ValueTypeNames.Float).ConnectToSource(tex.ConnectableAPI(),'a')
                material_info.append({'texture':str(file),'sha256':sha256(file)})
        for prim in stage.Traverse():
            if prim.IsA(UsdGeom.Mesh):UsdGeom.Mesh(prim).CreateDoubleSidedAttr().Set(True)
            schemas=prim.GetMetadata('apiSchemas')
            if schemas:prim.SetMetadata('apiSchemas',Sdf.TokenListOp.CreateExplicit([s for s in schemas.GetAppliedItems() if not s.startswith(('Physics','Physx','Newton','OmniGraph'))]))
            for attr in list(prim.GetAttributes()):
                if attr.GetName().startswith(('physics:','physx','omni:graph','omni:scripting')):prim.RemoveProperty(attr.GetName());continue
                times=attr.GetTimeSamples()
                if times:
                    value=attr.Get(Usd.TimeCode(times[0]))
                    for t in times:attr.ClearAtTime(t)
                    attr.Set(value)
        box=UsdGeom.BBoxCache(0,['default','render','proxy']).ComputeWorldBound(stage.GetDefaultPrim()).ComputeAlignedRange()
        target=build/name;stage.GetRootLayer().Export(str(target))
        rows[name]={'path':str(target),'root':'/Root','bounds':[list(box.GetMin()),list(box.GetMax())],
                    'source_url':url,'source_sha256':sha256(raw/name),'sha256':sha256(target),'source_meters_per_unit':scale,
                    'source_up_axis':str(up),'base_color_textures':material_info,
                    'unit_evidence':extras.get(name,{}).get('unit_evidence','源USD明确单位')}
    result={'parts':rows,'textures':[{'path':str(path),'source_url':url,'sha256':sha256(path)} for url,path in images.items()],
            'dependencies':dependencies,'material_note':'NVIDIA几何、基础色贴图与PBR常数；转UsdPreviewSurface，背景不含原物理/动作图',
            'compiler_sha256':sha256(Path(__file__)),'texture_wrap_policy':'repeat_s_t_v1'}
    (build/'manifest.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    tmp=cache/'manifest.tmp';tmp.write_text(json.dumps(result,ensure_ascii=False,indent=2));tmp.replace(cache/'manifest.json')
    return result
