"""重新打开实际USD，使用单个视口渲染交付预览，不启用机器人传感器。"""
import argparse,asyncio,json,math
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--output',required=True);args=p.parse_args()
directory=Path(args.directory).resolve();out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'hide_ui':True,'width':960,'height':720,'renderer':'RayTracedLighting'})
try:
 import numpy as np,itertools,carb
 import omni.usd
 from pxr import Usd,UsdGeom,UsdLux,Gf
 from isaacsim.core.rendering_manager import ViewportManager
 from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
 results={}
 carb.settings.get_settings().set('/persistent/app/viewport/displayOptions',0)
 for name in ('humanoid_folded','dual_arms_folded','left_arm_folded','right_arm_folded'):
  omni.usd.get_context().open_stage(str(directory/(name+'.usd')))
  for _ in range(4):app.update()
  stage=omni.usd.get_context().get_stage();root=stage.GetDefaultPrim()
  bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render']).ComputeWorldBound(root).ComputeAlignedBox()
  lo=np.array(bounds.GetMin());hi=np.array(bounds.GetMax());center=(lo+hi)*.5;extent=hi-lo
  studio='/ExportReview';stage.DefinePrim(studio,'Xform')
  dome=UsdLux.DomeLight.Define(stage,studio+'/Dome');dome.CreateIntensityAttr(700.)
  sun=UsdLux.DistantLight.Define(stage,studio+'/Key');sun.CreateIntensityAttr(1000.);UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(25,-35,-35))
  floor=UsdGeom.Cube.Define(stage,studio+'/Floor');floor.CreateSizeAttr(1.);floor.CreateDisplayColorAttr([Gf.Vec3f(.6)])
  xf=UsdGeom.Xformable(floor);xf.AddTranslateOp().Set(Gf.Vec3d(float(center[0]),float(center[1]),float(lo[2]-.011)));xf.AddScaleOp().Set(Gf.Vec3f(200,200,.02))
  camera=UsdGeom.Camera.Define(stage,studio+'/Camera');camera.CreateFocalLengthAttr(30.);camera.CreateHorizontalApertureAttr(30.);camera.CreateVerticalApertureAttr(22.5);camera.CreateClippingRangeAttr(Gf.Vec2f(.01,1000.))
  direction=np.array([1.,-1.,.42]);direction/=np.linalg.norm(direction)
  forward=-direction;right=np.cross(forward,[0.,0.,1.]);right/=np.linalg.norm(right);up=np.cross(right,forward)
  corners=np.array(list(itertools.product(*[[-e/2,e/2] for e in extent])))
  distance=float(np.max(corners@direction+1.12*np.maximum(np.abs(corners@right)/.5,np.abs(corners@up)/.375)))
  eye=center+direction*distance
  viewport=get_active_viewport();assert viewport;viewport.resolution=(960,720);viewport.camera_path=camera.GetPath()
  ViewportManager.set_camera_view(str(camera.GetPath()),eye=eye.tolist(),target=center.tolist())
  for _ in range(45):app.update()
  capture=capture_viewport_to_file(viewport,str(out/(name+'.png')));task=asyncio.ensure_future(capture.wait_for_result())
  while not task.done():app.update()
  task.result();results[name]={'file':name+'.png','bbox_min':lo.tolist(),'bbox_max':hi.tolist(),'camera':{'eye':eye.tolist(),'target':center.tolist()},'sensor_products_created':0}
  print('PREVIEW_RENDERED',name,flush=True)
 (out/'render_validation.json').write_text(json.dumps(results,indent=2))
finally:app.close()
