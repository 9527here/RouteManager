"""以全场实时刚体包络证明环境隔离，再对每套整机做完整局部窄相。"""
import itertools
import numpy as np


def inside(path,prefix):return path==prefix or path.startswith(prefix+'/')


class EnvironmentScope:
    def __init__(self,owner,index):
        self.owner=owner
        self.prefix=f'/World/envs/env_{index}'
    def contains(self,path):
        return inside(str(path),self.prefix) or inside(str(path),'/World/ground_plane')
    def check(self):self.owner.check()


class BatchIsolation:
    def __init__(self,sim,interface,origins,spacing):
        from pxr import Usd,UsdGeom,UsdPhysics
        self.sim,self.interface=sim,interface
        self.guard=None;self.last_tick=None;self.minimum_clearance=float('inf')
        self.origins=np.asarray(origins);self.half_width=float(spacing)/2
        self.paths=list(map(str,interface.view.prim_paths))
        self.centers=[];self.radii=np.zeros(len(self.paths));self.indices={p:i for i,p in enumerate(self.paths)}
        self.scopes=[EnvironmentScope(self,i) for i in range(len(origins))]
        for path in self.paths:
            owners=[i for i,s in enumerate(self.scopes) if inside(path,s.prefix)]
            if len(owners)!=1:raise RuntimeError('隔离证明遇到非环境刚体：'+path)
            self.centers.append(self.origins[owners[0],:2])
        self.centers=np.asarray(self.centers)
        cache=UsdGeom.BBoxCache(0,['default','render','proxy','guide'],False,True)
        transforms=UsdGeom.XformCache()
        self.collision_count=0;self.static_collision_count=0
        self.robot_collision_counts=[0]*len(origins)
        # 普通Traverse会跳过instance proxy中的网格，必须覆盖96个实际碰撞形状。
        for prim in Usd.PrimRange.Stage(sim.stage,Usd.TraverseInstanceProxies()):
            if not prim.HasAPI(UsdPhysics.CollisionAPI) or prim.GetAttribute('physics:collisionEnabled').Get() is False:continue
            self.collision_count+=1
            path=str(prim.GetPath())
            for i,scope in enumerate(self.scopes):
                if inside(path,scope.prefix+'/Workcell/Robot'):self.robot_collision_counts[i]+=1
            if inside(path,'/World/ground_plane'):continue
            owner=prim
            while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):owner=owner.GetParent()
            box=cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if box.IsEmpty():raise RuntimeError('碰撞体没有可验证包络：'+path)
            corners=np.array(list(itertools.product(*zip(box.GetMin(),box.GetMax()))))
            if not owner:
                owners=[i for i,s in enumerate(self.scopes) if inside(path,s.prefix)]
                if len(owners)!=1:raise RuntimeError('未知全局静态碰撞体：'+path)
                clearance=self.half_width-np.abs(corners[:,:2]-self.origins[owners[0],:2])
                if np.any(clearance<.1):raise RuntimeError('静态碰撞体超出环境边界：'+path)
                self.minimum_clearance=min(self.minimum_clearance,float(clearance.min()))
                self.static_collision_count+=1
                continue
            if str(owner.GetPath()) not in self.indices:raise RuntimeError('未知刚体碰撞：'+path)
            center=np.asarray(transforms.GetLocalToWorldTransform(owner).ExtractTranslation())
            radius=float(np.linalg.norm(corners-center,axis=1).max())
            if not np.isfinite(radius):raise RuntimeError('隔离包络非有限：'+path)
            index=self.indices[str(owner.GetPath())]
            self.radii[index]=max(self.radii[index],radius)
        if any(count!=96 for count in self.robot_collision_counts):
            raise RuntimeError('环境隔离证明未覆盖每套96个机器人碰撞体')
        self.check()

    def arm_guard(self):
        # 相机与视觉背景均先创建完；从此拓扑/尺寸/约束变化立即中止。
        from valve_feedback_cache import SceneGuard
        self.guard=SceneGuard(self.sim.stage)

    def check(self):
        if self.guard is not None:self.guard.check()
        tick=self.sim.get_physics_step_count()
        if tick==self.last_tick:return
        poses=np.asarray(self.interface.view.get_transforms())
        clearance=self.half_width-np.abs(poses[:,:2]-self.centers)-self.radii[:,None]
        if not np.isfinite(clearance).all() or np.any(clearance<.1):
            raise RuntimeError('刚体/隐藏碰撞包络越过环境安全边界，停止批采')
        self.minimum_clearance=min(self.minimum_clearance,float(clearance.min()))
        self.last_tick=tick

    def report(self):
        return {'pass':True,'environment_cell_half_width_m':self.half_width,
            'minimum_measured_boundary_clearance_m':self.minimum_clearance,
            'rigid_bodies':len(self.paths),'all_collision_shapes':self.collision_count,
            'static_collision_shapes':self.static_collision_count,
            'robot_collision_counts':self.robot_collision_counts,
            'method':'所有隐藏/可见碰撞几何的保守刚体球包络，每个物理步检查不越过各自XY隔离单元',
            'scopes':[s.prefix for s in self.scopes]}
