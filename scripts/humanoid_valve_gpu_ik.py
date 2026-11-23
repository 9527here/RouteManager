"""每环境一个CUDA线程融合URDF FK、TCP雅可比与6轴DLS，避免小张量内核风暴。"""
import warp as wp
wp.set_module_options({'enable_backward':False})

vec6=wp.types.vector(length=6,dtype=wp.float32)
mat63=wp.types.matrix(shape=(6,3),dtype=wp.float32)
mat66=wp.types.matrix(shape=(6,6),dtype=wp.float32)


@wp.func
def rotation_axis(a:wp.vec3,x:float):
    c=wp.cos(x);s=wp.sin(x);t=1.-c
    return wp.mat33(c+a[0]*a[0]*t,a[0]*a[1]*t-a[2]*s,a[0]*a[2]*t+a[1]*s,
        a[1]*a[0]*t+a[2]*s,c+a[1]*a[1]*t,a[1]*a[2]*t-a[0]*s,
        a[2]*a[0]*t-a[1]*s,a[2]*a[1]*t+a[0]*s,c+a[2]*a[2]*t)


@wp.kernel
def solve_ik(q:wp.array2d(dtype=float),goal:wp.array(dtype=wp.vec3),Rgoal:wp.array(dtype=wp.mat33),
    baseR:wp.array(dtype=wp.mat33),basep:wp.array(dtype=wp.vec3),offset:wp.array(dtype=wp.vec3),
    transforms:wp.array(dtype=wp.mat44),axes:wp.array(dtype=wp.vec3),moving:wp.array(dtype=int),
    limits:wp.array2d(dtype=float),result:wp.array2d(dtype=float)):
    env=wp.tid();value=vec6()
    for j in range(6):value[j]=q[env,j]
    for iteration in range(4):
        R=baseR[env];p=basep[env];origins=mat63();directions=mat63();k=int(0)
        for j in range(transforms.shape[0]):
            T=transforms[j]
            p=p+R*wp.vec3(T[0,3],T[1,3],T[2,3])
            R=R*wp.mat33(T[0,0],T[0,1],T[0,2],T[1,0],T[1,1],T[1,2],T[2,0],T[2,1],T[2,2])
            if moving[j]!=0:
                axis=R*axes[j]
                for c in range(3):origins[k,c]=p[c];directions[k,c]=axis[c]
                R=R*rotation_axis(axes[j],value[k]);k=k+1
        tcp=p+R*offset[env];d=goal[env]-tcp;E=Rgoal[env]*wp.transpose(R)
        angle=wp.acos(wp.clamp((wp.trace(E)-1.)*.5,-.9999999,.9999999))
        factor=float(.5)
        if angle>.001:factor=angle/(2.*wp.sin(angle))
        dr=factor*wp.vec3(E[2,1]-E[1,2],E[0,2]-E[2,0],E[1,0]-E[0,1])
        error=vec6(d[0],d[1],d[2],.25*dr[0],.25*dr[1],.25*dr[2]);J=mat66()
        for j in range(6):
            axis=wp.vec3(directions[j,0],directions[j,1],directions[j,2])
            linear=wp.cross(axis,tcp-wp.vec3(origins[j,0],origins[j,1],origins[j,2]))
            for c in range(3):J[c,j]=linear[c];J[c+3,j]=.25*axis[c]
        A=mat66();b=vec6()
        for i in range(6):
            for j in range(6):
                v=float(0.)
                for c in range(6):v=v+J[c,i]*J[c,j]
                if i==j:v=v+4.e-6
                A[i,j]=v
            v=float(0.)
            for c in range(6):v=v+J[c,i]*error[c]
            b[i]=v
        for pivot in range(6):
            denominator=A[pivot,pivot]
            for j in range(6):A[pivot,j]=A[pivot,j]/denominator
            b[pivot]=b[pivot]/denominator
            for row in range(6):
                if row!=pivot:
                    factor=A[row,pivot]
                    for j in range(6):A[row,j]=A[row,j]-factor*A[pivot,j]
                    b[row]=b[row]-factor*b[pivot]
        for j in range(6):value[j]=wp.clamp(value[j]+wp.clamp(b[j],-.08,.08),limits[j,0],limits[j,1])
    for j in range(6):result[env,j]=value[j]


class FusedIK:
    def __init__(self,origins,axes,moving,limits,device):
        import numpy as np
        self.transforms=wp.array(np.stack([v.detach().cpu().numpy()for v in origins]),dtype=wp.mat44,device=device)
        self.axes=wp.array(np.stack([v.detach().cpu().numpy()for v in axes]),dtype=wp.vec3,device=device)
        self.moving=wp.array(moving,dtype=int,device=device)
        self.limits=wp.from_torch(limits.contiguous())
    def solve(self,q,goal,Rgoal,baseR,basep,offset):
        import torch
        output=torch.empty_like(q)
        inputs=[wp.from_torch(q.contiguous()),wp.from_torch(goal.contiguous(),dtype=wp.vec3),
            wp.from_torch(Rgoal.contiguous(),dtype=wp.mat33),wp.from_torch(baseR.contiguous(),dtype=wp.mat33),
            wp.from_torch(basep.contiguous(),dtype=wp.vec3),wp.from_torch(offset.contiguous(),dtype=wp.vec3),
            self.transforms,self.axes,self.moving,self.limits,wp.from_torch(output)]
        stream=wp.stream_from_torch(torch.cuda.current_stream(q.device)) if q.device.type=='cuda' else None
        wp.launch(solve_ik,dim=len(q),inputs=inputs,device=str(q.device),stream=stream)
        return output
