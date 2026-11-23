"""嵌入USD的四舵轮控制节点；仅math/json，无文件、网络或外部控制模块依赖。"""
import math
import json
import time
from collections import deque
from itertools import product


def wrap(a):
    return (a+math.pi)%(2*math.pi)-math.pi


def approach(a,b,step):
    return a+max(-step,min(step,b-a))


class Controller:
    def __init__(self,config):
        self.cfg=config;self.last_time=None;self.targets=None;self.start=None;self.goal=None
        self.started=0.;self.duration=0.;self.ready_since=None;self.applied=[0.,0.,0.]
        self.yaw_ref=None;self.phase='等待反馈';self.stop_since=None;self.history=deque();self.hold_pose=None;self.epoch_started=time.monotonic()

    def update(self,t,received,command,names,q,qd,orientation,position):
        
        if self.last_time is not None and t<self.last_time-.01:self.__init__(self.cfg)
        cfg=self.cfg;mods=cfg['modules'];index={n:i for i,n in enumerate(names)}
        if any(m['steering_joint'] not in index or m['wheel_joint'] not in index for m in mods):
            return list(self.targets or [0.]*4),[0.]*4,'等待完整底盘反馈'
        steer=[q[index[m['steering_joint']]] for m in mods];rate=[qd[index[m['steering_joint']]] for m in mods]
        wheel_rates=[qd[index[m['wheel_joint']]] for m in mods]
        if self.targets is None:self.targets=list(steer)
        dt=1/60 if self.last_time is None else max(0.,min(.05,t-self.last_time));self.last_time=t
        x,y,z,w=orientation;yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        now=time.monotonic()
        timed_out=(received<self.epoch_started or now-received>.5 or received>now+.01 or not all(math.isfinite(v) for v in command))
        wheel_positions=[q[index[m['wheel_joint']]] for m in mods]
        self.history.append((t,wheel_positions,list(position[:2]),yaw))
        while len(self.history)>1 and self.history[1][0]<t-.15:self.history.popleft()
        stopped_feedback=False
        if len(self.history)>1 and t-self.history[0][0]>=.15-1e-5:
            spans=[max(r[1][i] for r in self.history)-min(r[1][i] for r in self.history) for i in range(4)]
            xy=[max(r[2][i] for r in self.history)-min(r[2][i] for r in self.history) for i in range(2)]
            angles=[wrap(r[3]-self.history[0][3]) for r in self.history]
            stopped_feedback=max(spans)<.01 and max(xy)<.0015 and max(angles)-min(angles)<.005
        desired=[0.,0.,0.] if timed_out else [max(-.15,min(.15,command[0])),max(-.15,min(.15,command[1])),max(-.25,min(.25,command[2]))]
        # 移动前保持已验的收臂运输姿态；夹爪和相机不纳入此互锁。
        unsafe=any(n not in index or abs(wrap(q[index[n]]-home))>.08 for n,home in cfg['transport_arm_home'].items())
        if unsafe:desired=[0.,0.,0.]
        stopped=math.hypot(desired[0],desired[1])<.001 and abs(desired[2])<.001
        if stopped:
            self.applied=[approach(v,0.,(.2 if i<2 else .5)*dt) for i,v in enumerate(self.applied)]
            if max(abs(v) for v in self.applied)<.0001:self.applied=[0.,0.,0.]
            self.goal=None;self.ready_since=None;self.yaw_ref=None
            phase='手臂姿态互锁停车' if unsafe else '指令超时停车' if timed_out else '零速停车'
            speeds=self._speeds(self.applied,steer,[0.]*4)
            return list(self.targets),speeds,phase
        if self.yaw_ref is None:self.yaw_ref=yaw
        goals=[]
        for m,actual in zip(mods,steer):
            px,py=m['pivot_xy'];vx=desired[0]-desired[2]*py;vy=desired[1]+desired[2]*px
            if math.hypot(vx,vy)<1e-5:goals.append(actual);continue
            angle=-math.atan2(vy,vx)
            candidates=[angle+k*math.pi for k in range(-2,3)]
            candidates=[v for v in candidates if m['limits_rad'][0]+.005<=v<=m['limits_rad'][1]-.005 and abs(v)<=math.pi/2+.001]
            if not candidates:return list(self.targets),[0.]*4,'目标舵角超出模型限位'
            # 最短转舵并允许轮子反转，避免横移附近来回翻转分支。
            previous=self.targets[len(goals)];best=min(candidates,key=lambda v:abs(v-actual));old=min(candidates,key=lambda v:abs(v-previous))
            goals.append(old if abs(old-actual)<=abs(best-actual)+math.radians(5) else best)
        if abs(desired[2])<1e-5:
            # 对称平移平衡四舵净转角；轮胎滚动平面允许±90等价分支，
            # 由轮速反号表达方向，不能让四个舵同向反扭矩扭动车身。
            heading=-math.atan2(desired[1],desired[0])
            while heading>math.pi/2:heading-=math.pi
            while heading<-math.pi/2:heading+=math.pi
            if abs(abs(heading)-math.pi/2)<.001:
                if self.goal is not None and all(abs(abs(v)-math.pi/2)<.001 for v in self.goal):goals=list(self.goal)
                else:
                    preferred=[-1.,1.,1.,-1.]
                    def cost(values):
                        delta=[a-b for a,b in zip(values,steer)]
                        return (round(abs(sum(delta)),7),max(abs(v) for v in delta),sum(v*v for v in delta),sum(abs(a-b*math.pi/2) for a,b in zip(values,preferred)))
                    goals=list(min(product([-math.pi/2,math.pi/2],repeat=4),key=cost))
            else:goals=[heading]*4
        changed=self.goal is None or max(abs(a-b) for a,b in zip(goals,self.goal))>math.radians(3)
        if changed:
            self.hold_pose=None;self.goal=goals;self.start=list(steer);self.started=t;self.duration=max(.15,1.5*max(abs(a-b) for a,b in zip(goals,steer))/.6);self.ready_since=None;self.stop_since=None
        # 大方向切换先实际停稳，再限速对舵。转向中只补偿实测胎面接触中心的偏心
        # 引起的接触点滚动速度，目标车身速度仍为0，避免反力拖动车身。
        error=max(abs(a-b) for a,b in zip(self.goal,steer))
        if error>math.radians(1.) or self.ready_since is None:
            if not stopped_feedback and self.stop_since is None:
                self.targets=list(steer);self.applied=[0.,0.,0.];self.started=t
                return self.targets,[0.]*4,'对舵前停轮'
            if self.stop_since is None:self.stop_since=t;self.start=list(steer);self.started=t;self.hold_pose=(list(position[:2]),yaw);self.yaw_ref=yaw
            u=max(0.,min(1.,(t-self.started)/self.duration));blend=u*u*(3-2*u)
            self.targets=[a+(b-a)*blend for a,b in zip(self.start,self.goal)]
            self.applied=[0.,0.,0.]
            # 平行轮静止时受横向静摩擦约束，不能靠滚轮速度消除任意小yaw误差。
            # 放行窗口1°，起步后仍相对停轮时朝向闭环修正；不能因0.5°残差永久卡住。
            if u>=1. and error<=math.radians(1.) and stopped_feedback and abs(wrap(yaw-self.hold_pose[1]))<math.radians(1.):
                if self.ready_since is None:self.ready_since=t
            else:self.ready_since=None
            return self.targets,self._hold_wheels(position,yaw,steer,rate),'限速对舵/稳定'
        if t-self.ready_since<.15:
            return list(self.targets),self._hold_wheels(position,yaw,steer,rate),'等待对舵稳定'
        self.targets=list(self.goal)
        target=list(desired)
        if abs(desired[2])<1e-5:target[2]=max(-.12,min(.12,-2.*wrap(yaw-self.yaw_ref)))
        else:self.yaw_ref=yaw
        self.applied=[approach(v,goal,(.12 if i<2 else .4)*dt) for i,(v,goal) in enumerate(zip(self.applied,target))]
        return self.targets,self._speeds(self.applied,steer,rate),'行驶'

    def _hold_wheels(self,position,yaw,steer,rate):
        if self.hold_pose is None:self.hold_pose=(list(position[:2]),yaw)
        target,angle=self.hold_pose;ex,ey=position[0]-target[0],position[1]-target[1]
        c,s=math.cos(yaw),math.sin(yaw);vx=max(-.025,min(.025,-2.*(c*ex+s*ey)));vy=max(-.025,min(.025,-2.*(-s*ex+c*ey)))
        wz=max(-.15,min(.15,-3.*wrap(yaw-angle)))
        return self._speeds([vx,vy,wz],steer,rate)

    def _speeds(self,twist,steer,rate):
        vx,vy,wz=twist;result=[]
        for m,a,qd in zip(self.cfg['modules'],steer,rate):
            c,s=math.cos(a),math.sin(a);dx,dy=m['offset_xy'];ox,oy=c*dx+s*dy,-s*dx+c*dy;px,py=m['pivot_xy']
            wx,wy=vx-wz*(py+oy)+qd*oy,vy+wz*(px+ox)-qd*ox
            speed=(wx*c-wy*s)*m['wheel_sign']/m['radius_m'];result.append(max(-2.,min(2.,speed)))
        return result


def setup(db):
    db.per_instance_state.controller=Controller(json.loads(db.inputs.configJson))


def compute(db):
    if not hasattr(db.per_instance_state,'controller'):setup(db)
    names=list(db.inputs.jointNames);q=list(db.inputs.positions);qd=list(db.inputs.velocities)
    if len(names)!=len(q) or len(names)!=len(qd) or not all(math.isfinite(v) for v in q+qd):
        db.outputs.steerAngles=[0.]*4;db.outputs.wheelSpeeds=[0.]*4;db.outputs.status='无效反馈，停车';db.outputs.phase=5;return True
    steer,wheels,status=db.per_instance_state.controller.update(db.inputs.time,db.inputs.receivedTime,list(db.inputs.command),names,q,qd,list(db.inputs.orientation),list(db.inputs.position))
    db.outputs.steerAngles=steer;db.outputs.wheelSpeeds=wheels;db.outputs.status=status
    db.outputs.phase=1 if status=='行驶' else 3 if '超时' in status else 4 if '互锁' in status else 2 if '舵' in status else 0
    return True
