"""同一Lab主线程中的逐环境执行器；保留已验阀门控制器接口。"""
from types import SimpleNamespace
import numpy as np
from robot_manager import RobotManager


class NativeArticulation:
    def __init__(self, view):
        if not view.check() or view.count!=1:raise RuntimeError('逐环境机器人视图无效')
        self._physics_view = view
        self.dof_names = list(view.shared_metatype.dof_names)
        self.body_names = list(view.shared_metatype.link_names)
        self.num_shapes = view.max_shapes
    def get_joint_positions(self):return self._physics_view.get_dof_positions().copy()
    def get_joint_velocities(self):return self._physics_view.get_dof_velocities().copy()
    def get_measured_joint_efforts(self):return self._physics_view.get_dof_projected_joint_forces().copy()
    def get_dof_limits(self):return self._physics_view.get_dof_limits().copy()
    def get_dof_index(self,name):return self.dof_names.index(name)
    def _set(self, getter, setter, values, joint_indices):
        full = np.asarray(getattr(self._physics_view,getter)()).copy()
        indices = np.arange(len(self.dof_names)) if joint_indices is None else joint_indices
        full[:,indices] = np.asarray(values,np.float32).reshape(1,-1)
        getattr(self._physics_view,setter)(full,np.array([0],np.uint32))
    def set_joint_position_targets(self,values,joint_indices=None):
        self._set('get_dof_position_targets','set_dof_position_targets',values,joint_indices)
    def set_joint_velocity_targets(self,values,joint_indices=None):
        self._set('get_dof_velocity_targets','set_dof_velocity_targets',values,joint_indices)


class LabClock:
    def __init__(self, sim):self.sim,self.enabled=sim,True
    @property
    def current_time(self):return self.sim.get_physics_step_count()*self.sim.get_physics_dt()
    def get_physics_dt(self):return self.sim.get_physics_dt()
    def is_playing(self):return self.enabled and self.sim.is_playing()
    def pause(self):self.enabled=False


class PhaseSink:
    def __init__(self):self.phase='initializing'
    def set_phase(self,phase):self.phase=phase


class NativePhysicsInterface:
    def __init__(self,sim,view,paths):
        self.sim=sim
        self.view=view.create_rigid_body_view(paths)
        self.indices={str(p):i for i,p in enumerate(self.view.prim_paths)}
        self.last_step=None
        self.poses=None
    def get_rigidbody_transformation(self,path):
        if path not in self.indices:return {'ret_val':False}
        now=self.sim.get_physics_step_count()
        if now!=self.last_step:
            self.poses=self.view.get_transforms().copy();self.last_step=now
        pose=self.poses[self.indices[path]]
        return {'ret_val':True,'position':pose[:3].tolist(),'rotation':pose[3:].tolist()}


class LabValveExecutor(RobotManager):
    def __init__(self, sim, simulation_view, native, root, config, mimic):
        self.world=LabClock(sim)
        self.articulation=NativeArticulation(native)
        self.robot_prim_path=root
        self._physics_sim_view=simulation_view
        self._config=config
        self._mimic_map=mimic
        self._mimic_targets=None
        self._vr_teleop=self._ros_controller=None
        self._motion=self._auto_pick=self._base_cmd=None
        self._urdf_mimic=None
        self._physics_view_fault=None
        self._vr_grip_open=.7
        self.phase_sink=PhaseSink()
        self._human_collection_runner=SimpleNamespace(recorder=self.phase_sink)
        self.waiting=False
    def _require_robot(self):
        if not self._physics_sim_view.is_valid or not self.articulation._physics_view.check():
            raise RuntimeError('Lab机器人原生物理视图失效，拒绝读写')
    def step(self,render=None):
        from greenlet import getcurrent
        self.waiting=True
        getcurrent().parent.switch()
        self.waiting=False
    def set_base_velocity(self,vx,wz,vy=0.):
        if any(abs(v)>0 for v in (vx,wz,vy)):raise RuntimeError('本批次仅认证世界固定台架')
        self._base_cmd=None
        return {'fixed_base':bool(self.articulation._physics_view.shared_metatype.fixed_base)}
