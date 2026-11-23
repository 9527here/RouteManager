"""嵌入USD的底盘目标写入器；共享PhysX句柄，只更新选中的舵/轮目标。"""


class BaseTensorWriter:
    def __init__(self, path, modules):
        import numpy as np
        from isaacsim.core.simulation_manager import SimulationManager
        self.np = np
        self.sim_view_owner = SimulationManager.get_physics_sim_view()
        self.view = self.sim_view_owner.create_articulation_view(path)
        names = list(self.view.shared_metatype.dof_names)
        self.steer = np.array([names.index(m['steering_joint']) for m in modules], dtype=np.int32)
        self.wheels = np.array([names.index(m['wheel_joint']) for m in modules], dtype=np.int32)
        self.last_steer = np.asarray(self.view.get_dof_position_targets())[0, self.steer].copy()
        self.last_wheels = np.asarray(self.view.get_dof_velocity_targets())[0, self.wheels].copy()
        self.position_writes = self.velocity_writes = self.wakes = 0

    def apply(self, steer, speeds):
        np = self.np
        a = np.asarray(steer, dtype=np.float32)
        v = np.asarray(speeds, dtype=np.float32)
        if a.shape != (4,) or v.shape != (4,) or not np.isfinite(a).all() or not np.isfinite(v).all():
            raise ValueError('底盘目标无效，不能继续写入驱动')
        pos_changed = bool(np.max(np.abs(a-self.last_steer)) > 1e-7)
        vel_changed = bool(np.max(np.abs(v-self.last_wheels)) > 1e-7)
        if not pos_changed and not vel_changed:
            return
        # 只回写同一实际速度唤醒，不能使用同时污染速度目标的高层set_joint_velocities。
        actual = np.asarray(self.view.get_dof_velocities()).copy()
        if not np.isfinite(actual).all():
            raise RuntimeError('底盘物理反馈无效')
        self.view.set_dof_velocities(actual, np.array([0], dtype=np.int32))
        self.wakes += 1
        if pos_changed:
            targets=np.asarray(self.view.get_dof_position_targets()).copy()
            targets[0,self.steer]=a
            self.view.set_dof_position_targets(targets,np.array([0],dtype=np.int32))
            self.last_steer = a.copy()
            self.position_writes += 1
        if vel_changed:
            targets=np.asarray(self.view.get_dof_velocity_targets()).copy()
            targets[0,self.wheels]=v
            self.view.set_dof_velocity_targets(targets,np.array([0],dtype=np.int32))
            self.last_wheels = v.copy()
            self.velocity_writes += 1


_swerve_compute = compute
_swerve_setup = setup


def setup(db):
    _swerve_setup(db)
    if hasattr(db.per_instance_state, 'tensor_writer'):
        del db.per_instance_state.tensor_writer


def compute(db):
    from isaacsim.core.simulation_manager import SimulationManager
    result = _swerve_compute(db)
    state = db.per_instance_state
    if SimulationManager.get_physics_sim_view() is None:
        return result
    if not hasattr(state, 'tensor_writer') or state.tensor_writer.sim_view_owner is not SimulationManager.get_physics_sim_view():
        state.tensor_writer = BaseTensorWriter(str(db.inputs.articulationPath), state.controller.cfg['modules'])
    state.tensor_writer.apply(list(db.outputs.steerAngles), list(db.outputs.wheelSpeeds))
    db.outputs.targetWrites = state.tensor_writer.position_writes + state.tensor_writer.velocity_writes
    db.outputs.targetWakes = state.tensor_writer.wakes
    return result
