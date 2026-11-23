"""精确URDF TCP解析雅可比与CUDA批量DLS；不使用PhysX质心雅可比。"""
import torch


def rotation(quat):
    q=quat/torch.linalg.vector_norm(quat,dim=-1,keepdim=True)
    x,y,z,w=q.unbind(-1)
    return torch.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
        2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
        2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],-1).reshape(*q.shape[:-1],3,3)


def skew(v):
    x,y,z=v.unbind(-1);zero=torch.zeros_like(x)
    return torch.stack([zero,-z,y,z,zero,-x,-y,x,zero],-1).reshape(*v.shape[:-1],3,3)


def rotvec(matrix):
    cosine=((matrix.diagonal(dim1=-2,dim2=-1).sum(-1)-1)/2).clamp(-1+1e-7,1-1e-7)
    angle=torch.acos(cosine)
    vector=torch.stack([matrix[...,2,1]-matrix[...,1,2],matrix[...,0,2]-matrix[...,2,0],matrix[...,1,0]-matrix[...,0,1]],-1)
    factor=torch.where(angle<1e-3,torch.full_like(angle,.5),angle/(2*torch.sin(angle)))
    return vector*factor[...,None]


def axis_rotation(axis,angle):
    K=skew(axis);identity=torch.eye(3,device=axis.device,dtype=axis.dtype)
    return identity+torch.sin(angle)[...,None,None]*K+(1-torch.cos(angle))[...,None,None]*(K@K)


class BatchedIK:
    def __init__(self,chain,limits,device):
        import arm_kin,numpy as np
        self.origins=[torch.tensor(arm_kin._T(arm_kin._rpy(*j['rpy']),np.array(j['xyz'])),device=device,dtype=torch.float32)for j in chain]
        self.axes=[torch.tensor(j['axis'],device=device,dtype=torch.float32)for j in chain]
        self.moving=[j['type']!='fixed' for j in chain]
        self.limits=torch.tensor(limits,device=device,dtype=torch.float32)
        self.fused=None
        if str(device).startswith('cuda'):
            import importlib
            importlib.invalidate_caches()
            from humanoid_valve_gpu_ik import FusedIK
            self.fused=FusedIK(self.origins,self.axes,self.moving,self.limits,str(device))
    def forward(self,q,base_R,base_p,offset):
        N=len(q);R=base_R;p=base_p;origins=[];axes=[];i=0
        for T,axis,moving in zip(self.origins,self.axes,self.moving):
            p=p+(R@T[:3,3].expand(N,3)[...,None]).squeeze(-1);R=R@T[:3,:3]
            if moving:
                origins.append(p);axes.append((R@axis.expand(N,3)[...,None]).squeeze(-1))
                R=R@axis_rotation(axis.expand(N,3),q[:,i]);i+=1
        tcp=p+(R@offset[...,None]).squeeze(-1)
        a=torch.stack(axes,dim=2);o=torch.stack(origins,dim=2)
        Jv=torch.linalg.cross(a.transpose(1,2),(tcp[...,None]-o).transpose(1,2)).transpose(1,2)
        return tcp,R,torch.cat((Jv,a),dim=1)
    def solve(self,q,goal,Rgoal,base_R,base_p,offset):
        if self.fused is not None:return self.fused.solve(q,goal,Rgoal,base_R,base_p,offset)
        identity=torch.eye(6,device=q.device).expand(len(q),6,6)
        weight=torch.tensor([1.,1.,1.,.25,.25,.25],device=q.device)
        for _ in range(6):
            tcp,R,J=self.forward(q,base_R,base_p,offset)
            error=torch.cat((goal-tcp,rotvec(Rgoal@R.transpose(1,2))),dim=1)*weight
            J=J*weight[None,:,None]
            solution=torch.linalg.solve_ex(J@J.transpose(1,2)+4e-6*identity,error[...,None],check_errors=False).result
            delta=(J.transpose(1,2)@solution).squeeze(-1).clamp(-.08,.08)
            q=(q+delta).maximum(self.limits[:,0]).minimum(self.limits[:,1])
        return q


def interp(x,xp,fp):
    index=torch.searchsorted(xp,x.contiguous()).clamp(1,len(xp)-1)
    return fp[index-1]+(fp[index]-fp[index-1])*(x-xp[index-1])/(xp[index]-xp[index-1])


class MechanicalHold:
    """逐物理步实测关节和指垫运动；不以四步平均掩盖往复振荡。"""
    def __init__(self,q,p,R,dt):
        self.previous=(q.clone(),p.clone(),R.clone());self.anchor=self.previous
        self.dt=dt;self.dwell=torch.zeros(len(q),device=q.device)
        self.window=torch.zeros(len(q),device=q.device,dtype=torch.bool)
        self.qualified=self.window.clone();self.samples=0
    def update(self,q,p,R,loaded):
        previous=self.previous
        qs=(q-previous[0]).abs().amax(1)/self.dt
        ps=torch.linalg.vector_norm(p-previous[1],dim=-1).amax(1)/self.dt
        rs=torch.linalg.vector_norm(rotvec(R@previous[2].transpose(-1,-2)),dim=-1).amax(1)/self.dt
        steady=loaded&(qs<.03)&(ps<.01)&(rs<.03)
        starting=steady&~self.window
        anchor_q=torch.where(starting[:,None],q,self.anchor[0])
        anchor_p=torch.where(starting[:,None,None],p,self.anchor[1])
        anchor_R=torch.where(starting[:,None,None,None],R,self.anchor[2])
        drift=(q-anchor_q).abs().amax(1)>=.02
        drift|=torch.linalg.vector_norm(p-anchor_p,dim=-1).amax(1)>=.002
        drift|=torch.linalg.vector_norm(rotvec(R@anchor_R.transpose(-1,-2)),dim=-1).amax(1)>=.017453292519943295
        self.dwell=torch.where(steady&~drift,torch.where(starting,0.,self.dwell+self.dt),0.)
        self.window=steady&~drift;self.qualified=self.window&(self.dwell>=.15)
        self.anchor=(anchor_q,anchor_p,anchor_R);self.previous=(q.clone(),p.clone(),R.clone());self.samples+=1
        self.metrics=torch.stack((qs,ps,rs,self.dwell,self.qualified.float()),dim=1)
        return self.qualified
