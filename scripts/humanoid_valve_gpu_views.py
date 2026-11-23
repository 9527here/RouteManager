"""CUDA原生视图与只读CPU审计适配；热控制直接使用原始Torch批量视图。"""
import numpy as np


class HostView:
    def __init__(self,native):self.native=native
    def __getattr__(self,name):
        value=getattr(self.native,name)
        if not callable(value):return value
        if name.startswith('get_'):
            def read(*a,**kw):
                result=value(*a,**kw)
                return result.detach().cpu().numpy() if hasattr(result,'detach') else result
            return read
        if name.startswith('set_'):
            def write(data,indices):
                import torch
                parameter=name in ('set_dof_stiffnesses','set_dof_dampings','set_dof_max_forces','set_dof_max_velocities')
                device='cpu' if parameter and getattr(self.native,'_param_device',-1)==-1 else self.native.get_transforms().device if hasattr(self.native,'get_transforms') else self.native.get_dof_positions().device
                value(torch.as_tensor(data,dtype=torch.float32,device=device),torch.as_tensor(indices.astype(np.int32),device=device))
            return write
        return value


class HostSimulationView:
    def __init__(self,native):self.native=native
    def __getattr__(self,name):return getattr(self.native,name)
    def create_articulation_view(self,paths):return HostView(self.native.create_articulation_view(paths))
    def create_rigid_body_view(self,paths):
        shared=getattr(self,'shared_rigid_interface',None)
        if shared is not None and isinstance(paths,list) and all(p in shared.indices for p in paths):
            return SharedRigidSubset(shared,paths)
        return HostView(self.native.create_rigid_body_view(paths))


class SharedRigidSubset:
    def __init__(self,interface,paths):
        self.interface=interface;self.prim_paths=paths;self.count=len(paths)
        self.indices=[interface.indices[p]for p in paths]
    def get_transforms(self):
        self.interface.get_rigidbody_transformation(self.prim_paths[0])
        return self.interface.poses[self.indices]


class BatchReadback:
    def __init__(self,sim,native):self.sim,self.native=sim,native;self.tick=None;self.values={}
    def clear(self):
        self.tick=None;self.values.clear()
        if hasattr(self.native,'clear'):self.native.clear()
    def commands_changed(self):
        for k in ('get_dof_position_targets','get_dof_velocity_targets'):self.values.pop(k,None)
    def read(self,name):
        tick=self.sim.get_physics_step_count()
        if tick!=self.tick:self.values.clear();self.tick=tick
        if name not in self.values:
            result=getattr(self.native,name)()
            self.values[name]=result.detach().cpu().numpy() if hasattr(result,'detach') else result
        return self.values[name]


class CombinedRigidView:
    """关节链用批量ArticulationView读位姿；独立刚体才用RigidBodyView。"""
    def __init__(self,native,art,paths,sim):
        import torch
        self.art=art;self.prim_paths=list(paths);self.count=len(paths)
        links=[str(p)for row in art.link_paths for p in row]
        standalone=[p for p in self.prim_paths if p not in links]
        self.other=DeviceStepCache(sim,native.create_rigid_body_view(standalone))
        self.sim=sim;self.cpu_key=None;self.cpu_values=None
        art.children.append(self.other)
        all_paths=links+list(map(str,self.other.prim_paths))
        self.order=torch.tensor([all_paths.index(p)for p in self.prim_paths],device=art.get_dof_positions().device)
    def get_transforms(self):
        import torch
        key=(self.sim.get_physics_step_count(),self.art.generation,self.other.generation)
        if key==self.cpu_key:return self.cpu_values
        values=torch.cat((self.art.get_link_transforms().reshape(-1,7),self.other.get_transforms()),dim=0)
        self.cpu_values=values[self.order].detach().cpu().numpy();self.cpu_key=key
        return self.cpu_values
    def subset_gpu(self,paths):
        import torch
        indices=torch.tensor([list(map(str,self.other.prim_paths)).index(p)for p in paths],device=self.order.device)
        return SimpleGPUSubset(self.other,indices)


class SimpleGPUSubset:
    def __init__(self,view,indices):self.view,self.indices=view,indices
    def get_transforms(self):return self.view.get_transforms()[self.indices]


class DeviceStepCache:
    """同一物理步的原生CUDA状态只抓取一次；写目标只使目标缓存失效。"""
    def __init__(self,sim,native):
        self.sim,self.native=sim,native;self.tick=None;self.values={};self.generation=0;self.children=[]
    def clear(self):
        self.tick=None;self.values.clear();self.generation+=1
        for child in self.children:child.clear()
    def __getattr__(self,name):
        value=getattr(self.native,name)
        if name.startswith('get_') and callable(value):
            def read(*args,**kwargs):
                tick=self.sim.get_physics_step_count()
                if tick!=self.tick:self.values.clear();self.tick=tick
                if name not in self.values:self.values[name]=value(*args,**kwargs)
                return self.values[name]
            return read
        if name.startswith('set_') and callable(value):
            def write(*args,**kwargs):
                result=value(*args,**kwargs);self.values.pop('get_'+name[4:],None);return result
            return write
        return value


class RowHostView:
    def __init__(self,cache,index):self.readback_cache=cache;self.index=index;self.native=cache.native
    @property
    def count(self):return 1
    @property
    def link_paths(self):return [self.native.link_paths[self.index]]
    @property
    def prim_paths(self):return [self.native.prim_paths[self.index]]
    def __getattr__(self,name):
        if name.startswith('get_'):
            return lambda:self.readback_cache.read(name)[self.index:self.index+1]
        if name.startswith('set_'):
            def write(data,indices):
                import torch
                getter='get_'+name[4:]
                full=getattr(self.native,getter)().clone()
                full[self.index:self.index+1]=torch.as_tensor(data,device=full.device,dtype=full.dtype)
                getattr(self.native,name)(full,torch.tensor([self.index],device=full.device,dtype=torch.int32))
                self.readback_cache.clear()
            return write
        return getattr(self.native,name)


class TensorContacts:
    def __init__(self,sim,native,executors):
        self.sim=sim;self.executors=executors
        paths=[list(map(str,e.articulation._physics_view.link_paths[0])) for e in executors]
        self.names=[p.rsplit('/',1)[-1] for p in paths[0]]
        self.pad=[self.names.index('right_gripper_'+s+'_pad_link') for s in ('left','right')]
        if any([p.rsplit('/',1)[-1] for p in row]!=self.names for row in paths):raise RuntimeError('GPU接触过滤机器人身体顺序不同')
        wheels=[e.valve_root+'/wheel_link' for e in executors]
        for row,wheel in zip(paths,wheels):
            for path in [wheel]+[row[k]for k in self.pad]:
                if 'PhysxContactReportAPI' not in sim.stage.GetPrimAtPath(path).GetAppliedSchemas():
                    raise RuntimeError('GPU接触报告API未配置：'+path)
        self.view=native.create_rigid_contact_view(wheels,filter_patterns=paths,max_contact_data_count=128*len(self.names)*len(executors))
        if self.view.sensor_count!=len(executors) or self.view.filter_count!=len(self.names):raise RuntimeError('GPU接触sensor/filter维度错误')
        self.tick=None;self.cpu_tick=None
    def gpu(self):
        import torch
        tick=self.sim.get_physics_step_count()
        if tick==self.tick:return self.impulses,self.counts,self.penetration
        force,point,normal,separation,counts,starts=self.view.get_normal_contact_data(1.)
        counts=counts.long();starts=starts.long()
        if force.device.type!='cuda':raise RuntimeError('接触缓冲没有驻留CUDA')
        slots=torch.arange(128,device=force.device)
        ids=(starts[...,None]+slots).long().clamp(0,len(force)-1)
        valid=slots<counts[...,None]
        self.impulses=torch.where(valid,force.reshape(-1)[ids].abs(),0.).sum(-1)
        self.penetration=torch.where(valid,(-separation.reshape(-1)[ids]).clamp_min(0.),0.).amax(-1)
        self.separation=torch.where(valid,separation.reshape(-1)[ids],float('inf')).amin(-1)
        self.counts=counts
        overflow=((counts<0)|(counts>128)).any()|((counts>0)&((starts<0)|(starts+counts>len(force)))).any()|(counts.sum()>len(force))
        if bool(overflow):raise RuntimeError('GPU接触点容量不足，拒绝截断承载证据')
        self.tick=tick
        return self.impulses,self.counts,self.penetration
    def read_cpu(self,index):
        impulse,counts,penetration=self.gpu()
        if self.cpu_tick!=self.tick:
            self.host=impulse.detach().cpu().numpy();self.host_counts=counts.detach().cpu().numpy();self.host_penetration=penetration.detach().cpu().numpy();self.cpu_tick=self.tick
        values=self.host[index];numbers=self.host_counts[index];pads=self.pad
        other=values.copy();other[pads]=0.
        result={'available':True,'wheel_report_api':True,'pad_report_apis':{n:True for n in ('right_gripper_left_pad_link','right_gripper_right_pad_link')},
            'read_succeeded':True,'load_verifiable':True,'sample_scope':'current physics step only',
            'unexpected_robot_normal_impulse_Ns':float(other.sum()),'unexpected_robot_load_bearing':bool(other.sum()>0),
            'contact_count':int(numbers.sum()),'impulse_sum_Ns':float(values.sum()),'events':[],
            'load_measurement_source':{'normal':'PhysX CUDA RigidContactView normal contact data',
                'impulse':'get_normal_contact_data(dt=1), sum of absolute scalar normal impulses per filtered rigid-body pair; N*s',
                'criterion':'finite normal impulse > 0, no guessed load threshold'}}
        for side,pad in zip(('left','right'),pads):
            result.update({side+'_pad_touching':bool(numbers[pad]>0),side+'_pad_load_bearing':bool(values[pad]>0),
                side+'_pad_normal_impulse_Ns':float(values[pad]),side+'_pad_penetration_m':float(self.host_penetration[index,pad])})
        return result
