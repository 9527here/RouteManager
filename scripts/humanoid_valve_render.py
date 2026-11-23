"""把实际PhysX刚体位姿发布到可视层；不写物理状态、目标或USD。"""
import numpy as np


class NativeVisualPoseBridge:
    def __init__(self,sim,executors):
        import usdrt
        from pxr import UsdGeom,UsdUtils
        from isaaclab_physx.renderers.isaac_rtx_renderer_utils import ensure_isaac_rtx_render_update
        self.sim,self.executors=sim,executors
        ensure_isaac_rtx_render_update(force=True)
        self.stage=usdrt.Usd.Stage.Attach(UsdUtils.StageCache.Get().GetId(sim.stage).ToLongInt())
        self.stage.SynchronizeToFabric()
        self.view=executors[0]._physics_interface.view
        cache=UsdGeom.XformCache()
        self.bindings=[]
        for path in self.view.prim_paths:
            path=str(path)
            prim=self.stage.GetPrimAtPath(path)
            if not prim:raise RuntimeError('可视刚体路径缺失：'+path)
            matrix=np.array(cache.GetLocalToWorldTransform(sim.stage.GetPrimAtPath(path)))
            scale=np.linalg.norm(matrix[:3,:3],axis=1)
            xform=usdrt.Rt.Xformable(prim)
            self.bindings.append((xform.CreateWorldPositionAttr(),xform.CreateWorldOrientationAttr()))
            xform.CreateWorldScaleAttr().Set(usdrt.Gf.Vec3f(*map(float,scale)))
        indices={str(path):i for i,path in enumerate(self.view.prim_paths)}
        self.pad_indices=[]
        for executor in executors:
            self.pad_indices.append([indices[next(path for path in indices if path.startswith(executor.robot_prim_path+'/')
                and path.endswith('/right_gripper_'+side+'_pad_link'))] for side in ('left','right')])
        self.max_error_m=0.

    def render(self):
        import usdrt
        import omni.kit.app
        caches={id(cache):cache for e in self.executors
            if (cache:=getattr(e.articulation._physics_view,'readback_cache',None)) is not None}
        for cache in caches.values():cache.clear()
        before=[]
        for executor in self.executors:
            view=executor.articulation._physics_view
            before.append({name:np.array(getattr(view,name)()).copy() for name in
                ['get_dof_positions','get_dof_velocities','get_root_transforms','get_root_velocities',
                 'get_dof_position_targets','get_dof_velocity_targets']})
        tick=self.sim.get_physics_step_count()
        transforms=self.view.get_transforms().copy()
        for (position,orientation),pose in zip(self.bindings,transforms):
            position.Set(usdrt.Gf.Vec3d(*map(float,pose[:3])))
            orientation.Set(usdrt.Gf.Quatf(float(pose[6]),usdrt.Gf.Vec3f(*map(float,pose[3:6]))))
            error=float(np.linalg.norm(np.asarray(position.Get())-pose[:3]))
            self.max_error_m=max(self.max_error_m,error)
            if error>1e-6:raise RuntimeError('可视刚体与原生PhysX位置不同步')
        play=self.sim.get_setting('/app/player/playSimulations')
        update=self.sim.get_setting('/physics/fabricUpdateTransformations')
        try:
            # 原生Fabric在当前嵌套URDF上保留旧世界覆盖；本帧只发布实测可视位姿。
            self.sim.set_setting('/app/player/playSimulations',False)
            self.sim.set_setting('/physics/fabricUpdateTransformations',False)
            omni.kit.app.get_app().update()
        finally:
            self.sim.set_setting('/physics/fabricUpdateTransformations',bool(update))
            self.sim.set_setting('/app/player/playSimulations',True if play is None else bool(play))
        for (position,orientation),pose in zip(self.bindings,transforms):
            if np.linalg.norm(np.asarray(position.Get())-pose[:3])>1e-6:
                raise RuntimeError('渲染后可视位姿被旧缓存覆盖')
        for cache in caches.values():cache.clear()
        if not np.array_equal(transforms,self.view.get_transforms()):
            raise RuntimeError('可视同步意外改变原生刚体位姿')
        if self.sim.get_physics_step_count()!=tick:raise RuntimeError('可视同步意外推进物理')
        for executor,previous in zip(self.executors,before):
            view=executor.articulation._physics_view
            if any(not np.array_equal(values,getattr(view,name)()) for name,values in previous.items()):
                raise RuntimeError('可视同步意外改变机器人原生状态/目标')

    def pad_positions(self):
        return np.array([[list(self.bindings[index][0].Get()) for index in pair] for pair in self.pad_indices])
