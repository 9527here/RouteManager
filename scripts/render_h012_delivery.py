"""重开实际交付USD验证材质/隐藏相机图标，以及隐藏状态下的RGB取图。"""
import argparse,asyncio,hashlib,itertools,json,time,traceback
from pathlib import Path

p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--output',required=True);args=p.parse_args()
directory=Path(args.directory).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':960,'renderer':'RayTracedLighting'})
try:
 import numpy as np,carb
 from PIL import Image
 import omni.usd,omni.kit.app
 import omni.replicator.core as rep
 from pxr import Usd,UsdGeom,UsdLux,UsdShade,Gf,Sdf
 from isaacsim.core.rendering_manager import ViewportManager
 from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
 omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate('isaacsim.sensors.experimental.rtx',True)
 from isaacsim.sensors.experimental.rtx import RtxCamera,CameraSensor
 settings=carb.settings.get_settings();settings.set('/rtx/post/dlss/execMode',2)
 settings.set('/rtx/post/tonemap/op',4)
 reports={}
 def save_view(path):
  capture=capture_viewport_to_file(get_active_viewport(),str(path));task=asyncio.ensure_future(capture.wait_for_result())
  while not task.done():app.update()
  task.result()
  for _ in range(100):
   app.update()
   if path.exists() and path.stat().st_size>1000:break
   time.sleep(.01)
  assert path.exists(),str(path)
  image=np.asarray(Image.open(path).convert('RGB'))
  assert image.mean()>20 and image.std()>12,(str(path),float(image.mean()),float(image.std()))
  return {'image':path.name,'size':list(image.shape),'mean':float(image.mean()),'std':float(image.std())}
 for filename in ['h012_full_robot.usd','h012_dual_arms.usd']:
  omni.usd.get_context().open_stage(str(directory/filename))
  for _ in range(5):app.update()
  stage=omni.usd.get_context().get_stage();root=stage.GetDefaultPrim();stem=Path(filename).stem
  expected_count=7 if 'full' in filename else 2
  cameras=[p for p in Usd.PrimRange(root) if p.IsA(UsdGeom.Camera)]
  assert len(cameras)==expected_count and all(UsdGeom.Imageable(p).ComputeVisibility()=='invisible' for p in cameras)
  assert not any(p.HasAuthoredReferences() or p.HasAuthoredPayloads() for p in Usd.PrimRange(root))
  assert not stage.GetRootLayer().subLayerPaths
  assets=[]
  for p in Usd.PrimRange(root):
   for a in p.GetAttributes():
    if a.GetTypeName()==Sdf.ValueTypeNames.Asset and a.Get() and a.Get().path:assets.append(str(a.GetPath()))
  assert not assets,assets
  bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render']).ComputeWorldBound(root).ComputeAlignedBox()
  lo=np.array(bounds.GetMin());hi=np.array(bounds.GetMax());center=(lo+hi)*.5;extent=hi-lo
  studio='/DeliveryReview';stage.DefinePrim(studio,'Xform')
  dome=UsdLux.DomeLight.Define(stage,studio+'/Dome');dome.CreateIntensityAttr(700.)
  sun=UsdLux.DistantLight.Define(stage,studio+'/Key');sun.CreateIntensityAttr(1000.)
  UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(25,-35,-35))
  floor=UsdGeom.Cube.Define(stage,studio+'/Floor');floor.CreateSizeAttr(1.);floor.CreateDisplayColorAttr([Gf.Vec3f(.55)])
  xf=UsdGeom.Xformable(floor);xf.AddTranslateOp().Set(Gf.Vec3d(float(center[0]),float(center[1]),float(lo[2]-.011)));xf.AddScaleOp().Set(Gf.Vec3f(200,200,.02))
  review=UsdGeom.Camera.Define(stage,studio+'/Camera');review.CreateFocalLengthAttr(30.);review.CreateHorizontalApertureAttr(30.);review.CreateVerticalApertureAttr(22.5);review.CreateClippingRangeAttr(Gf.Vec2f(.01,1000.))
  UsdGeom.Imageable(review).MakeInvisible()
  viewport=get_active_viewport();assert viewport
  viewport.resolution_scale=1.;viewport.resolution=(1280,960);viewport.camera_path=review.GetPath()
  views={};corners=np.array(list(itertools.product(*[[-e/2,e/2] for e in extent])))
  for label,direction in [('oblique',[1,-1,.42]),('front',[1,0,.2]),('side',[0,-1,.2]),('top',[.1,-.15,1])]:
   direction=np.array(direction,dtype=float);direction/=np.linalg.norm(direction)
   forward=-direction;right=np.cross(forward,[0.,0.,1.]);right/=np.linalg.norm(right);up=np.cross(right,forward)
   distance=float(np.max(corners@direction+1.12*np.maximum(np.abs(corners@right)/.5,np.abs(corners@up)/.375)))
   eye=center+direction*distance
   ViewportManager.set_camera_view(str(review.GetPath()),eye=eye.tolist(),target=center.tolist())
   for _ in range(45 if label=='oblique' else 18):app.update()
   views[label]=save_view(out/(stem+'_'+label+'.png'))
   print('VIEW_RENDERED',stem,label,flush=True)
  rgb_rows=[]
  for prim in cameras:
   assert prim.GetAttribute('routeManager:stream').Get()=='RGB'
   w,h=map(int,prim.GetAttribute('routeManager:resolution').Get())
   attrs={a.GetName():a.Get() for a in prim.GetAttributes() if a.HasAuthoredValueOpinion() and not a.GetName().startswith('xformOp')}
   local=UsdGeom.Xformable(prim).GetLocalTransformation()
   authoring=RtxCamera(str(prim.GetPath()),reset_xform_op_properties=False)
   sensor=CameraSensor(authoring,resolution=(h,w),annotators=['rgb'])
   for name,value in attrs.items():prim.GetAttribute(name).Set(value)
   xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(local)
   assert UsdGeom.Imageable(prim).ComputeVisibility()=='invisible'
   # 空工作台视角可能只看到均匀地面，低方差不代表相机失效。
   # 临时在该光轴前放三个色块作为取图验收目标，不写回USD文件。
   targets=studio+'/RgbTestTargets';stage.DefinePrim(targets,'Xform')
   world=UsdGeom.XformCache().GetLocalToWorldTransform(prim)
   for i,(offset,color) in enumerate([((-.14,0,-.65),(.65,.015,.015)),((.14,0,-.65),(.015,.03,.65)),((0,.18,-.65),(.015,.55,.02))]):
    cube=UsdGeom.Cube.Define(stage,targets+'/Cube'+str(i));cube.CreateSizeAttr(.18)
    UsdGeom.Xformable(cube).AddTranslateOp().Set(world.Transform(Gf.Vec3d(*offset)))
    material=UsdShade.Material.Define(stage,targets+'/Material'+str(i));shader=UsdShade.Shader.Define(stage,targets+'/Material'+str(i)+'/Surface');shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.6)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
   raw=None
   attempts=[]
   for _ in range(8):
    rep.orchestrator.step(delta_time=0.,pause_timeline=False)
    for tick in range(5):app.update()
    value=sensor._annotators['rgb'].get_data(device='cpu')
    if isinstance(value,dict):value=value.get('data')
    if hasattr(value,'numpy'):value=value.numpy()
    if value is not None and np.asarray(value).size==h*w*4:
     raw=np.asarray(value).reshape(h,w,4)[:,:,:3].copy()
     attempts.append({'mean':float(raw.mean()),'std':float(raw.std())})
     if raw.mean()>12 and raw.std()>8:break
   (out/(stem+'_'+prim.GetName()+'_debug.json')).write_text(json.dumps({'attempts':attempts,'has_raw':raw is not None,'visibility':UsdGeom.Imageable(prim).ComputeVisibility()},indent=2))
   assert raw is not None and raw.mean()>12 and raw.std()>8,prim.GetPath()
   image_path=out/(stem+'_'+prim.GetName()+'.png');Image.fromarray(raw).save(image_path)
   rgb_rows.append({'camera':prim.GetName(),'image':image_path.name,'resolution_wh':[w,h],
       'visibility':'invisible','rgb_works_when_hidden':True,'mean':float(raw.mean()),'std':float(raw.std()),
       'temporary_test_color_blocks':True,
       'intrinsics_source':prim.GetAttribute('routeManager:intrinsicsSource').Get(),
       'handeye_applied':prim.GetAttribute('routeManager:handEyeApplied').Get()})
   sensor._hydra_texture.hydra_texture.set_updates_enabled(False);sensor._invalidate_sensor()
   stage.RemovePrim(targets)
   print('HIDDEN_CAMERA_RGB_VERIFIED',stem,prim.GetName(),flush=True)
  reports[stem]={'file':filename,'sha256':hashlib.sha256((directory/filename).read_bytes()).hexdigest(),
    'status':'passed','views':views,'rgb_cameras':rgb_rows,'external_asset_dependencies':0,
    'robot_camera_helpers_hidden':True,'runtime_json_read':False,'product_file_modified':False}
  (out/'render_validation.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2))
 assert len(reports)==2
except Exception:
 (out/'failure.txt').write_text(traceback.format_exc());raise
finally:app.close()
