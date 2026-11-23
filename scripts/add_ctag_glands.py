"""厂家M10格兰头/短出线补件：当前服务会话预览，不改原USD或机构参数。"""
import hashlib
import json
from pathlib import Path

import numpy as np


def correct_factory_clocking(stage):
    """以原ROS灯孔Y+对应完整CAD指示灯Z-，修正旧的180度装配判断。"""
    from pxr import UsdPhysics,Gf
    root=stage.GetPrimAtPath('/World/H012Preview')
    if root.GetCustomDataByKey('routeManager:indicatorClockingCorrected'):
        return
    turn=Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),180.))
    for side in ('left','right'):
        prim=next(p for p in stage.Traverse() if p.GetName()==side+'_arm_to_gripper_joint')
        j=UsdPhysics.Joint(prim);q=j.GetLocalRot0Attr().Get();old=Gf.Matrix4d().SetRotate(Gf.Quatd(q.GetReal(),Gf.Vec3d(q.GetImaginary())))
        new=(turn*old).ExtractRotationQuat();j.GetLocalRot0Attr().Set(Gf.Quatf(new.GetReal(),Gf.Vec3f(new.GetImaginary())))
    root.SetCustomDataByKey('routeManager:indicatorClockingCorrected',True)


def author_geometry(stage,directory):
    from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Sdf,Gf
    out=Path(directory);source=np.load(out/'gland_geometry.npz');placement=json.loads((out/'placement.json').read_text())
    assert stage.GetPrimAtPath('/World/H012Preview').GetCustomDataByKey('routeManager:indicatorClockingCorrected'), '须先按厂家指示灯/出线面完成坐标校正'
    stage.SetEditTarget(stage.GetSessionLayer());roots={}
    mats={}
    for name,srgb,rough,metal in [('gland',[.72,.73,.75],.35,.12),('cable',[.22,.22,.22],.72,0.)]:
        path='/World/H012Preview/SideLookdevMaterials/ctag_'+name
        mat=UsdShade.Material.Define(stage,path);shader=UsdShade.Shader.Define(stage,path+'/Surface');shader.CreateIdAttr('UsdPreviewSurface')
        c=np.array(srgb);c=np.where(c<=.04045,c/12.92,((c+.055)/1.055)**2.4)
        shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*c))
        shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(rough);shader.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(metal)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');mats[name]=mat
    for side in ('left','right'):
        base=next(p for p in stage.Traverse() if p.GetName()==side+'_gripper_link' and p.HasAPI(UsdPhysics.RigidBodyAPI))
        path=str(base.GetPath().AppendChild('electrical_outlet'));assert not stage.GetPrimAtPath(path)
        root=UsdGeom.Xform.Define(stage,path).GetPrim();UsdGeom.Xformable(root).MakeMatrixXform().Set(Gf.Matrix4d(1));roots[side]=path
        root.SetCustomDataByKey('routeManager:sourceStepSha256',placement['source_sha256'])
        root.SetCustomDataByKey('routeManager:mountBasis',placement['flange_datum'])
        root.SetCustomDataByKey('routeManager:previewPolicy','厂家CAD外形补件与网格净空检查；短线刚性随动，不模拟柔性线束')
        for name,material in [('m10_cable_gland','gland'),('short_cable','cable')]:
            v=source[name+'_v'];f=source[name+'_f'];mesh=UsdGeom.Mesh.Define(stage,path+'/'+name)
            mesh.CreatePointsAttr(v.tolist());mesh.CreateFaceVertexCountsAttr([3]*len(f));mesh.CreateFaceVertexIndicesAttr(f.ravel().tolist())
            UsdGeom.Xformable(mesh).MakeMatrixXform().Set(Gf.Matrix4d(1));mesh.CreateDoubleSidedAttr(True)
            mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateExtentAttr([v.min(0).tolist(),v.max(0).tolist()])
            normals=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]]);normals/=np.maximum(np.linalg.norm(normals,axis=1)[:,None],1e-15)
            mesh.CreateNormalsAttr(np.repeat(normals,3,axis=0).tolist());mesh.SetNormalsInterpolation('faceVarying')
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mats[material])
            mesh.GetPrim().CreateAttribute('routeManager:geometryPreviewOnly',Sdf.ValueTypeNames.Bool,custom=True).Set(True)
            actual,_=UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial();assert actual.GetPath()==mats[material].GetPath()
            assert not mesh.GetPrim().HasAPI(UsdPhysics.RigidBodyAPI) and not mesh.GetPrim().HasAPI(UsdPhysics.CollisionAPI)
    return roots


def install(executor,directory):
    import logging
    import omni.usd
    from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Sdf,Gf
    from isaacsim.core.prims import Articulation
    from scripts.physics_view_guard import acknowledge_rebuilt_view
    out=Path(directory);source=np.load(out/'gland_geometry.npz');placement=json.loads((out/'placement.json').read_text())
    stage=omni.usd.get_context().get_stage();assert not executor.world.is_playing()
    assert all(x['passed'] for x in json.loads((out/'clearance_preflight.json').read_text()))
    assert not getattr(getattr(executor,'_shell_wrist_follow_check',None),'running',False)
    def physics_signature():
        digest=hashlib.sha256();count=0
        for p in stage.Traverse():
            if not (p.HasAPI(UsdPhysics.RigidBodyAPI) or p.IsA(UsdPhysics.Joint)):continue
            for a in p.GetAttributes():
                name=a.GetName()
                if not name.startswith(('physics:','physx','newton:','drive:')) or name in ('physics:velocity','physics:angularVelocity'):continue
                digest.update((str(p.GetPath())+'|'+name+'|'+repr(a.Get())).encode());count+=1
        return {'sha256':digest.hexdigest(),'attributes':count}
    before=physics_signature();executor._ctag_gland_session_backup=Sdf.Layer.CreateAnonymous('before_ctag_glands.usda');executor._ctag_gland_session_backup.TransferContent(stage.GetSessionLayer())
    camera_before={k:np.asarray(UsdGeom.Xformable(stage.GetPrimAtPath(r['path'])).GetLocalTransformation()) for k,r in executor._shell_camera_records.items()}
    old=executor.articulation;executor.world.scene.remove_object(old.name,registry_only=True);executor._ctag_gland_previous_art=old;executor.articulation=None;executor.world.stop()
    roots=author_geometry(stage,out)
    # SyntheticData/几何拓扑改动后先更新Sensor，最后新建物理包装器，避免沿用旧view。
    helper=Path('/home/jy/RouteManager/outputs/humanoid_named_20261113/refresh_sensors.py')
    exec(compile(helper.read_text(),str(helper),'exec'),{'executor':executor})
    executor.world.reset();art=executor.world.scene.add(Articulation(executor.robot_prim_path,name='ctag_gland_preview_robot',reset_xform_properties=False));art.initialize();executor.articulation=art
    q=np.asarray(art.get_joint_positions()).reshape(-1);assert np.isfinite(q).all() and np.max(np.abs(q-executor._shell_motion_home))<.002
    art.set_joint_position_targets(executor._shell_motion_home[executor._shell_motion_controlled].reshape(1,-1),joint_indices=executor._shell_motion_controlled)
    native=executor._native_mimic_map_from_stage(list(art.dof_names));executor._mimic_map=native;executor._mimic_targets=None
    executor._native_mimic_followers={i for rows in native.values() for i,_ in rows};executor._gripper_followers=executor._native_mimic_followers.copy()
    executor.world.pause();acknowledge_rebuilt_view(executor,logging.getLogger('ctag_gland_preview'))
    after=physics_signature();assert after==before,(before,after)
    cache=UsdGeom.XformCache();directions=[]
    for side,path in roots.items():
        base=stage.GetPrimAtPath(path).GetParent();m=cache.GetLocalToWorldTransform(base)
        key=('CAM-06' if side=='left' else 'CAM-07')+'/RGB';record=executor._shell_camera_records[key]
        cam=cache.GetLocalToWorldTransform(stage.GetPrimAtPath(record['path']));port=np.asarray(m.TransformDir(Gf.Vec3d(*placement['gripper_gland_radial_axis'])));tool=np.asarray(m.TransformDir(Gf.Vec3d(0,0,1)))
        camera=np.asarray(cam.ExtractTranslation())-np.asarray(m.ExtractTranslation());camera-=tool*np.dot(camera,tool);camera/=np.linalg.norm(camera)
        row={'side':side,'world_outlet_axis':port.tolist(),'down_alignment':float(port@[0,0,-1]),'camera_opposition_dot':float(port@camera),'root':path}
        assert row['down_alignment']>.999 and row['camera_opposition_dot']<-.999,row
        directions.append(row)
    for key,record in executor._shell_camera_records.items():
        assert np.allclose(np.asarray(UsdGeom.Xformable(stage.GetPrimAtPath(record['path'])).GetLocalTransformation()),camera_before[key],atol=1e-10),key
    executor._ctag_gland_roots=roots;executor._ctag_gland_directory=str(out)
    result={'parts_added':4,'source':placement,'directions':directions,'physics_before':before,'physics_after':after,'native_dofs':len(art.dof_names),'native_links':len(art.body_names),'native_followers':len(executor._native_mimic_followers),'camera_local_mounts_preserved':True,'paused':True,'exported':False,'geometry_policy':'补固定随动外形，无新增刚体、关节、碰撞或质量；完整三角网格独立做净空验证'}
    (out/'installation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    return result


def install_panel(executor):
    import omni.ui as ui
    import omni.usd,omni.kit.app
    from pxr import UsdGeom,Gf
    from isaacsim.core.rendering_manager import ViewportManager
    from omni.kit.viewport.utility import get_active_viewport
    old=getattr(executor,'_ctag_gland_window',None)
    if old is not None:old.visible=False
    window=ui.Window('夹爪格兰头与下出线',width=358,height=340);window.position_x=14
    cameras=getattr(executor,'_shell_camera_window',None)
    window.position_y=max(625,float(cameras.position_y)+float(cameras.height)+12) if cameras else 625
    executor._ctag_gland_pending=None
    with window.frame:
        with ui.VStack(spacing=5):
            ui.Label('厂家M10格兰头＋短出线，尺寸1:1',height=23)
            ui.Label('出线口朝下／状态灯孔朝上、与相机同侧',height=23)
            ui.Label('短线为随动外形，未做柔性线束仿真',height=23)
            if getattr(executor,'_shell_right_handeye_calibration',None):ui.Label('右腕已应用实测手眼 · 由相机面板查看',height=23)
            elif getattr(executor,'_ctag_gland_motion_result',None):ui.Label('复查：左右各153帧，两指/指垫均可见',height=23)
            for key,label in [('right','查看右夹爪出线近景'),('left','查看左夹爪出线近景'),('indicator','查看出线口对面的状态灯孔'),('both','查看双臂整体姿态')]:
                ui.Button(label,height=30,clicked_fn=lambda k=key:setattr(executor,'_ctag_gland_pending',k))
            ui.Label('左右腕相机仍可从左侧面板切换',height=23)
            ui.Label('仅当前服务预览 · 尚未重新导出',height=23)
    def update(event):
        key=executor._ctag_gland_pending
        if key is None:return
        executor._ctag_gland_pending=None;executor._shell_camera_pending_view=None
        stage=omni.usd.get_context().get_stage();viewport=get_active_viewport();viewport.camera_path=getattr(executor,'_shell_review_camera_path','/OmniverseKit_Persp')
        width=int(getattr(executor,'_shell_viewport_width',1920));viewport.resolution=(width,round(width*.75))
        cam=UsdGeom.Camera(stage.GetPrimAtPath(str(viewport.camera_path)));cam.GetFocalLengthAttr().Set(30.);cam.GetHorizontalApertureAttr().Set(30.);cam.GetVerticalApertureAttr().Set(22.5)
        cache=UsdGeom.XformCache()
        if key=='both':eye=[1.45,-1.65,.48];target=[.35,0.,.37]
        elif key=='indicator':
            base=stage.GetPrimAtPath(executor._ctag_gland_roots['right']).GetParent();m=cache.GetLocalToWorldTransform(base)
            target=np.asarray(m.Transform(Gf.Vec3d(0,.0375,.0555)));eye=target+np.array([.04,-.21,.13]);cam.GetFocalLengthAttr().Set(40.)
        else:
            base=stage.GetPrimAtPath(executor._ctag_gland_roots[key]).GetParent();m=cache.GetLocalToWorldTransform(base)
            axis=json.loads(Path(executor._ctag_gland_directory,'placement.json').read_text())['gripper_gland_radial_axis']
            target=np.asarray(m.Transform(Gf.Vec3d(0,.025*axis[1],.078)))
            eye=target+np.array([.117,-.39 if key=='right' else .39,-.208])
        # 审阅相机经过多轮视口操作可能混有旧xformOp；直接写完整局部矩阵，
        # 避免TransformPrimCommand在近景切换时叠上旧变换。
        world=Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float,eye)),Gf.Vec3d(*map(float,target)),Gf.Vec3d(0,0,1)).GetInverse()
        prim=cam.GetPrim();parent=cache.GetLocalToWorldTransform(prim.GetParent())
        xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder();xf.MakeMatrixXform().Set(world*parent.GetInverse())
        coi=prim.GetAttribute('omni:kit:centerOfInterest')
        if coi:coi.Set(world.GetInverse().Transform(Gf.Vec3d(*map(float,target))))
        executor._shell_camera_current_view='格兰头'+key
    executor._ctag_gland_subscription=omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(update,name='格兰头近景切换')
    executor._ctag_gland_window=window;executor._ctag_gland_pending='right'
