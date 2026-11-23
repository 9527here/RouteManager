"""将已封存的 H012/D3 真实连杆位姿烘焙成 Isaac Sim 可直接打开的 USD 回放层。"""
import os
from pathlib import Path
import numpy as np

from scripts.human_episode_replay import episode_file, validate
from scripts.human_episode_store import committed,relative_file


def bake(scene, trace, output, identity):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
    from scipy.spatial.transform import Rotation
    output = Path(output).resolve()
    if output.exists() or output.suffix.lower()!=".usda":
        raise ValueError("请为三维回放指定新的 .usda 文件")
    output.parent.mkdir(parents=True,exist_ok=True)
    with np.load(trace,allow_pickle=False) as data:
        t = data["source_timestamp_ns"]
        poses = data["poses"]
        paths = [str(p) for p in data["paths"]]
        lit = data["lamp_on"]
        lamp_path = str(data["lamp_path"].item())
    if (not len(t) or np.any(np.diff(t)<=0) or poses.shape!=(len(t),len(paths),7) or len(lit)!=len(t)
            or not np.isfinite(poses).all() or not np.allclose(np.linalg.norm(poses[:,:,3:],axis=2),1.,atol=1e-4)):
        raise ValueError("连杆位姿、四元数或源时间有误")
    stage = Usd.Stage.CreateInMemory()
    stage.GetRootLayer().subLayerPaths=[os.fspath(Path(scene).resolve())]
    stage.SetTimeCodesPerSecond(30);stage.SetFramesPerSecond(30)
    stage.SetStartTimeCode(0.);stage.SetEndTimeCode(float((t[-1]-t[0])*30/1e9))
    stage.GetRootLayer().customLayerData = dict(sourceEpisode=identity,timeSource="isaac_simulation_time")
    # 回放从已经保存的测量值播放，原工位的控制图和物理驱动不应改写姿态。
    stage.OverridePrim("/D3/LampFeedback").SetActive(False)
    for p in stage.Traverse():
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
        if p.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(p).CreateJointEnabledAttr(False)
    ops=[]
    for path in paths:
        prim=stage.GetPrimAtPath(path)
        if not prim or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError(f"回放场景缺少轨迹中的刚体 {path}")
        xf=UsdGeom.Xformable(prim); xf.ClearXformOpOrder()
        op=xf.AddTransformOp(opSuffix="recordedWorld")
        xf.SetResetXformStack(True)
        ops.append(op)
    unit=Sdf.Path(lamp_path)
    core=stage.GetPrimAtPath(unit.AppendChild("CoreCylinder"))
    vis=[]
    for name in ("CylinderOff","CylinderOn"):
        prim=stage.DefinePrim(unit.AppendChild("Recorded"+name),core.GetTypeName())
        prim.GetReferences().AddInternalReference(core.GetPath())
        mat=UsdShade.Material.Get(stage,unit.AppendPath("Looks/"+name))
        if not mat:
            raise ValueError("回放缺少储能灯明暗材质")
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)
        vis.append(UsdGeom.Imageable(prim).CreateVisibilityAttr())
    UsdGeom.Imageable(core).CreateVisibilityAttr("invisible")
    for i,stamp in enumerate(t):
        tc=Usd.TimeCode(float((stamp-t[0])*30/1e9))
        for pose,op in zip(poses[i],ops,strict=True):
            m=np.eye(4);m[:3,:3]=Rotation.from_quat(pose[3:]).as_matrix();m[:3,3]=pose[:3]
            op.Set(Gf.Matrix4d(m.T.tolist()),tc)
        for j,v in enumerate(vis):
            v.Set("inherited" if j==int(lit[i]) else "invisible",tc)
    layer=stage.GetRootLayer()
    # 最终引用相对于输出位置。只在匿名层构图，验证通过后一次写出。
    layer.subLayerPaths=[os.path.relpath(scene,output.parent)]
    layer.Export(str(output))
    check=Usd.Stage.Open(str(output))
    cache=UsdGeom.XformCache(Usd.TimeCode(check.GetEndTimeCode()))
    for j,path in enumerate(paths):
        mat=np.asarray(cache.GetLocalToWorldTransform(check.GetPrimAtPath(path))).T
        if not np.allclose(mat[:3,3],poses[-1,j,:3],atol=1e-5) or not np.allclose(mat[:3,:3],Rotation.from_quat(poses[-1,j,3:]).as_matrix(),atol=1e-5):
            raise RuntimeError("回放末帧与源连杆位姿不一致："+path)
    return dict(output=str(output),source_frames=len(t),bodies=len(paths))


def run(args):
    path=episode_file(args.dataset,args.episode)
    validate(path)
    root,row,assets=committed(path)
    refs={x.get("asset_type"):x["uri"] for x in assets}
    if not {"d3_workcell_stage","d3_link_poses"}<=refs.keys():
        raise ValueError("此轨迹缺少 D3 场景或逐控制帧刚体位姿")
    from isaacsim import SimulationApp
    app=SimulationApp({"headless":True,"hide_ui":True,"extra_args":["--/app/renderer/enabled=false"]})
    failed=True
    try:
        result=bake(relative_file(root,refs["d3_workcell_stage"]),relative_file(root,refs["d3_link_poses"]),
                    args.output,row["episode_id"]+" / "+row["sha256"])
        failed=False
        print(result,flush=True)
        return result
    finally:
        app.close(exit_code=int(failed))
