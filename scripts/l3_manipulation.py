"""人形旋钮/螺丝压板接触执行器：只命令机器人，机构角度来自PhysX实际反馈。"""
import json,math,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from l3_robot_contact import L3RobotContact

def bounded_turn_after_grip(actual_deg,target_deg,lower_deg,upper_deg,maximum_deg):
    if target_deg<lower_deg-1e-5 or target_deg>upper_deg+1e-5:raise ValueError('任务目标超出机构机械限位')
    actual=float(np.clip(actual_deg,lower_deg,upper_deg))
    goal=actual+float(np.clip(target_deg-actual,-maximum_deg,maximum_deg))
    return goal,goal-actual_deg


class L3Manipulation(L3RobotContact):
    def __init__(self,executor,device,output):
        self.executor=executor;self.station=executor._l3_station;self.device=device
        self.runtime=self.station.runtime;self.item=self.runtime.catalog[device]
        self.output=Path(output);self.output.mkdir(parents=True,exist_ok=True)
        self.root=self.runtime.prefix+'/'+device
        self.side='right';self.events=[];self.motion_paths=[];self.motion_timing=[]
        original=executor._cabinet_probe
        self.probe=SimpleNamespace(stage=self.runtime.stage,iface=original.iface,
            controls={},_pose=original._pose,_write=self.write,capture=self.capture)
        self.records=[];self.grasped=False
        if getattr(executor,'_workcell_output',None):
            (Path(executor._workcell_output)/'active.json').write_text(json.dumps({'output':str(self.output)}))
    def _contact_step(self):
        if (self.output/'STOP').exists():self.station._robot_cancel=True
        before=float(self.executor.world.current_time)
        super()._contact_step()
        now=float(self.executor.world.current_time)
        if now<=before:raise RuntimeError('物理仿真已暂停或没有推进，动作已停止')
        if now-getattr(self,'_progress_at',-1e9)>=.25:
            self._progress_at=now
            self.write('progress.json',{'phase':self.station._status,'joint':getattr(self,'joint',None),
                'angle_deg':math.degrees(self.joint_value(self.joint))if hasattr(self,'joint')else None,
                'grasped':self.grasped,'sim_time':now,'rotation_samples':len(self.records)})
    def joint_value(self,joint):
        view=self.runtime.devices[self.device]
        return float(np.asarray(view.get_joint_positions()).reshape(-1)[view.dof_names.index(joint)])
    def set_target(self,joint):
        from valve_feedback import capture
        bodies={'selector_turn':'Handle','upper_turn':'UpperNut','lower_turn':'LowerNut','bridge_swing':'Bridge'}
        self.joint=joint;self.body=self.root+'/'+bodies[joint]
        self.probe.controls={'target':{'body1':self.body,'joint':self.root+'/Joints/'+joint}}
        self._listen('target')
        self.sample=capture(self.executor,self.root,joint_path=self.root+'/Joints/'+joint)
        self.pad_sources=self.sample['state']['sides']['right']['pad_support_sources']
        self.geometry=self.sample['geometry'];self.vertices=np.asarray(self.geometry['support_vertices_local_m'])
        if joint=='selector_turn':
            from valve_feedback import _mesh_vertices_in_body
            part=self.probe.stage.GetPrimAtPath(self.root+'/Handle/GripCollisionHandle')
            if not part:raise RuntimeError('旋钮下把手碰撞体尚未分件，禁止夹持整个圆盘')
            self.vertices=_mesh_vertices_in_body(part,self.probe.stage.GetPrimAtPath(self.body))
            self.geometry=dict(self.geometry,support_vertices_local_m=self.vertices.tolist())
        self.axis=np.asarray(self.sample['wheel_joint']['axis_world'])
        self.axis_point=np.asarray(self.sample['wheel_joint']['axis_point_world'])
        self.contact_config={'wheel_report_api':True,'pad_report_apis':self.sample['contacts']['pad_report_apis']}
        self.write(joint+'_geometry.json',self.sample)
    def body_pose(self):
        view=self.runtime.devices[self.device];name=self.body.rsplit('/',1)[-1]
        values=np.asarray(view._physics_view.get_link_transforms()).reshape(-1,7)
        index=list(view.body_names).index(name);row=values[index]
        return row[:3].copy(),Rotation.from_quat(row[3:]).as_matrix()
    def pad_measure(self):
        table=self.executor._link_pose_table();fp,fq=table['right_gripper_base_link']
        fR=Rotation.from_quat(fq,scalar_first=True).as_matrix()
        if not hasattr(self,'_front_reference_points'):
            refs=[]
            for i,source in enumerate(self.pad_sources):
                leaf=source['body'].rsplit('/',1)[-1];p,q=table[leaf];B=Rotation.from_quat(q,scalar_first=True).as_matrix()
                vertices=np.asarray(source['support_vertices_local_m'])
                x=B.T@fR[:,0];y=B.T@fR[:,1];z=B.T@fR[:,2]
                inner=float(np.max(vertices@x) if i==0 else np.min(vertices@x))
                point=np.linalg.solve(np.vstack([x,y,z]),[inner,.5*(np.max(vertices@y)+np.min(vertices@y)),np.max(vertices@z)-.002])
                refs.append((leaf,point))
            self._front_reference_points=refs
        world=[]
        for leaf,point in self._front_reference_points:
            p,q=table[leaf];world.append(p+Rotation.from_quat(q,scalar_first=True).apply(point))
        center=.5*(world[0]+world[1]);local=fR.T@(center-fp)
        self.pad_front_asymmetry_m=abs(float((world[1]-world[0])@fR[:,2]))
        gap=float((world[1]-world[0])@fR[:,0])*1000.
        return center,local,fR,gap,np.array([1.,0.,0.])
    def solve(self,point,R,seed=None):
        chain,q,A,base,limits,names=self._kinematics();_,tcp,_,_,_=self.pad_measure()
        return self._solve_pose(chain,A,base,limits,np.asarray(point)-R@tcp,R,q if seed is None else seed)
    def move_tcp(self,point,R):
        for _ in range(4):
            goal=self.solve(point,R);self._move_arm(goal,settle=120)
            actual,_,actual_R,_,_=self.pad_measure()
            if np.linalg.norm(actual-point)<.0015 and Rotation.from_matrix(R@actual_R.T).magnitude()<math.radians(1.):return
        raise RuntimeError('接近末端未收敛至1.5毫米/1度，已停止')
    def contacts(self):
        from valve_feedback import _contacts
        return _contacts(self.probe.stage,self.body,self.executor.robot_prim_path,self.contact_config)
    def grip(self,point,R,width):
        from l3_contact_grasp import close_loaded
        close_loaded(self,self.body,self.vertices,self.joint)
        self.grasped=True;self.capture(self.joint+'_grasp.png')

    def turn_once(self,target_deg,max_degrees=120.):
        from valve_plan import grasp_rotation,axis_rotation
        from valve_runtime import _load_bearing_pads
        self.station._status='人形动作：测量夹持位置'
        current=math.degrees(self.joint_value(self.joint))
        limit=270. if self.joint in ('upper_turn','lower_turn') else max_degrees
        delta=float(np.clip(target_deg-current,-limit,limit))
        p,B=self.body_pose()
        from valve_grasp_region import apply_region
        v=self.vertices;local=(v.min(0)+v.max(0))*.5
        if self.joint=='selector_turn':
            from l3_grasp_geometry import lower_handle_profile
            profile=lower_handle_profile(v);v=profile['vertices'];local=profile['point']
        else:
            local[0]=v[:,0].max()-.002
            region=apply_region(self.geometry,{'point_local_m':local.tolist(),'axis':'X','half_span_m':.002})
            v=np.asarray(region['grasp_support_vertices_local_m'])
        point=p+B@local
        if self.joint=='selector_turn':
            # 指垫垂直宽23mm；中心放在把手末端以下，避免指垫上缘碰到圆盘。
            point=p+B@local
        self.write(self.joint+'_grasp_region.json',{'local_point':local.tolist(),'vertices':v.tolist(),'source_collision_unchanged':True})
        baseR=grasp_rotation(self.axis,0.)
        if self.joint=='selector_turn':
            z=-self.axis/np.linalg.norm(self.axis);jaw=B@profile['jaw'];jaw-=z*float(z@jaw);jaw/=np.linalg.norm(jaw)
            baseR=np.column_stack([jaw,np.cross(z,jaw),z])
        # 选择当前最邻近且全部转动路点可达的滚转，不猜左右轴方向。
        candidates=[]
        for roll in ((0.,180.) if self.joint=='selector_turn' else (0.,180.,90.,270.)):
            R=axis_rotation(self.axis,roll)@baseR
            try:
                pre=self.solve(point+self.axis*.05,R)
                grasp=self.solve(point,R,pre)
                endR=axis_rotation(self.axis,delta)@R
                previous=grasp
                for sample_angle in np.linspace(0.,delta,max(2,int(abs(delta)/5)+1))[1:]:
                    rotation=axis_rotation(self.axis,sample_angle)
                    sample_tcp=self.axis_point+rotation@(point-self.axis_point)
                    if self.joint in ('upper_turn','lower_turn'):
                        sample_tcp+=self.axis*sample_angle/360.*self.runtime.profile['plate']['screw_pitch_m']
                    solved=self.solve(sample_tcp,rotation@R,previous)
                    if np.max(abs(solved-previous))>.3:raise RuntimeError('圆弧IK分支跳变')
                    previous=solved
                candidates.append((float(np.max(abs(pre-self._arm_feedback()[0]))),R,pre,grasp))
            except RuntimeError:continue
        if not candidates:raise RuntimeError('当前站位或滚转不能到达夹持/转动路点')
        _,R,pre,_=min(candidates,key=lambda x:x[0])
        jaw=R[:,0];world=v@B.T+p;width=float(np.ptp(world@jaw)*1000.)
        opening=min(1000.,1+999*(width+8)/self.executor._config['gripper']['stroke_mm'])
        self.executor.set_gripper_position(side='right',position=opening)
        for _ in range(60):self._contact_step()
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=(point+self.axis*.28+np.array([0.,-.13,.08])).tolist(),target=point.tolist())
        self.station._status='人形动作：正在接近并夹持'
        pre_point=point+self.axis*.05
        self.move_tcp(pre_point,R);self.move_tcp(point,R)
        self.grip(point,R,width)
        actual_tcp,_,actual_R,_,_=self.pad_measure();p0,B0=self.body_pose()
        start_angle=self.joint_value(self.joint)
        view=self.runtime.devices[self.device];limits=np.asarray(view.get_dof_limits()).reshape(-1,2)[list(view.dof_names).index(self.joint)]
        goal_degrees,delta=bounded_turn_after_grip(math.degrees(start_angle),target_deg,math.degrees(limits[0]),math.degrees(limits[1]),limit)
        goal_angle=math.radians(goal_degrees)
        angular_speed=15. if self.joint in ('upper_turn','lower_turn') else 25.
        duration=max(.5,1.875*abs(delta)/angular_speed)  # 参考25°/s，待实测。
        dt=float(self.executor.world.get_rendering_dt());steps=max(2,int(math.ceil(duration/dt)))
        previous_q=self._arm_feedback()[0];loss=0.;start_time=float(self.executor.world.current_time)
        self.station._status='人形动作：真实夹持转动'
        for i in range(1,steps+1):
            u=i/steps;blend=u**3*(10-15*u+6*u*u);angle=math.radians(delta)*blend
            rot=axis_rotation(self.axis,math.degrees(angle));tcp=self.axis_point+rot@(actual_tcp-self.axis_point)
            if self.joint in ('upper_turn','lower_turn'):
                tcp+=self.axis*angle/(2*math.pi)*self.runtime.profile['plate']['screw_pitch_m']
            goal=self.solve(tcp,rot@actual_R,previous_q)
            speed=(goal-previous_q)/dt
            caps=np.array([.5]*5+[.8 if self.joint in ('upper_turn','lower_turn')else .5])
            if np.any(abs(speed)>caps):
                raise RuntimeError('转动轨迹超出右臂参考速度，已停止')
            self.executor.send_joint_command(goal.tolist(),duration=0,joint_names=[f'right_arm_{j}_joint'for j in range(1,7)])
            self._set_arm_velocity(speed);self._contact_step();previous_q=goal
            contacts=self.contacts();both=all(_load_bearing_pads(contacts))
            loss=0. if both else loss+dt
            if loss>.15:raise RuntimeError('旋转中指垫失载，已停止')
            value=self.joint_value(self.joint)
            self.records.append({'joint':self.joint,'time':float(self.executor.world.current_time),'actual_deg':math.degrees(value),'target_deg':math.degrees(start_angle+angle),'both_loaded':both,'arm_command_q':goal.tolist(),'arm_actual_q':self._arm_feedback()[0].tolist(),
                'left_pad_impulse_Ns':contacts['left_pad_normal_impulse_Ns'],'right_pad_impulse_Ns':contacts['right_pad_normal_impulse_Ns']})
            if abs(math.degrees(value)-goal_degrees)<=.5 or delta*(value-goal_angle)>=0.:break
        self._set_arm_velocity(np.zeros(6))
        for _ in range(15):self._contact_step()
        actual=math.degrees(self.joint_value(self.joint))
        for correction in range(3):
            remaining=math.degrees(goal_angle)-actual
            if abs(remaining)<=1.5:break
            if abs(remaining)>8.:raise RuntimeError('转动跟随偏差超过8度，停止反馈修正')
            current_tcp,_,current_R,_,_=self.pad_measure()
            rotation=axis_rotation(self.axis,remaining)
            tcp_goal=self.axis_point+rotation@(current_tcp-self.axis_point)
            if self.joint in ('upper_turn','lower_turn'):
                tcp_goal+=self.axis*remaining/360.*self.runtime.profile['plate']['screw_pitch_m']
            self._move_arm(self.solve(tcp_goal,rotation@current_R),settle=90)
            actual=math.degrees(self.joint_value(self.joint))
            self.records.append({'joint':self.joint,'correction':correction+1,'actual_deg':actual,'target_deg':math.degrees(goal_angle),'time':float(self.executor.world.current_time)})
        self.write('rotation_feedback.json',self.records)
        if abs(actual-math.degrees(goal_angle))>4.:raise RuntimeError(f'机构转角未到位：目标{math.degrees(goal_angle):.1f}°，实测{actual:.1f}°')
        self.station._status='人形动作：正在松爪退出'
        self.executor.set_gripper_position(side='right',position=opening)
        for _ in range(60):self._contact_step()
        self.grasped=False
        current_tcp,_,current_R,_,_=self.pad_measure()
        self.move_tcp(current_tcp+self.axis*.06,current_R)
        return actual
    def rotate(self,joint,target_deg):
        self.set_target(joint);tries=0
        while abs(math.degrees(self.joint_value(joint))-target_deg)>3.:
            self.turn_once(target_deg);tries+=1
            if tries>10:raise RuntimeError('转动重夹次数超限')
        return math.degrees(self.joint_value(joint))
    def release_and_retreat(self):
        (self.output/'STOP').unlink(missing_ok=True);self.station._robot_cancel=False
        self.executor.set_gripper_position(side='right',position=700)
        for _ in range(90):self._contact_step()
        point,_,R,_,_=self.pad_measure()
        reachable=None
        for distance in (.10,.08,.06,.04):
            candidate=point+self.axis*distance
            try:self.solve(candidate,R)
            except RuntimeError:continue
            reachable=candidate;break
        if reachable is None:raise RuntimeError('轴向退出IK不可达，保持姿态等待处理')
        self.move_tcp(reachable,R)
        self.grasped=False;self.recovery_required=False
        self.executor.set_gripper_position(side='right',position=7)
        for _ in range(90):self._contact_step()

    def recover_to_transport(self):
        from arm_transit_safety import ArmTransitSafety
        config=json.loads((Path(__file__).parents[1]/'assets/l3_operable/verified_transport_pose.json').read_text())
        goal=np.asarray(config['by_side']['right']['goal_q'])
        safety=ArmTransitSafety(self.executor,self.output/'recovery_geometry')
        q0,poses0=safety.refresh();indices=[safety.model.names.index(f'right_arm_{i}_joint')for i in range(1,7)]
        start=q0[indices];groups=['right_arm','right_hand']
        for u in np.linspace(0.,1.,max(40,int(np.ceil(np.max(abs(goal-start))/.005)))):
            q=q0.copy();q[indices]=start+(goal-start)*u
            poses=safety.model.fk(q,poses0[safety.model.root]);poses.update({k:v for k,v in poses0.items()if k not in safety.model.cluster})
            nearest,_=safety._nearest(poses,safety._external_pairs,groups)
            if any(hit and hit['distance_m']<.005 for hit in nearest.values()):
                raise RuntimeError('收臂环境净空不足5毫米，保持停止')
        self._move_arm(goal,settle=180)

    def run(self,action,target_deg=None):
        if not self.executor.world.is_playing():raise RuntimeError('物理仿真尚未启动，不能发送接触动作')
        if not self.executor.articulation._physics_view.shared_metatype.fixed_base:
            raise RuntimeError('新接触流程先在固定台架验证，不能在自由底盘上强行执行')
        effort=np.asarray(self.runtime.devices[self.device]._physics_view.get_dof_actuation_forces())
        if np.any(abs(effort)>1e-9):raise RuntimeError('机构仍有外部测试力，禁止叠加人形接触')
        initial=self.runtime.states[self.device]
        already=(self.item['kind']=='selector'and target_deg is not None and abs(math.degrees(initial['angle_rad'])-target_deg)<3.)or(self.item['kind']=='plate'and ((action=='plate_in'and initial.get('connected'))or(action=='plate_out'and initial.get('out'))))
        if already:return {'pass':False,'already_at_target':True,'motion_executed':False,'execution_mode':'robot_contact',
            'message':'当前已在目标状态，未产生新的机械臂接触动作'}
        saved=self._arm_feedback()[0];result={'pass':False,'execution_mode':'robot_contact','device':self.device,'action':action,'phases':[],
            'robot_native_fixed_base':True,'calibrated_to_user_hardware':False,
            'source_sha256':self.item['source_sha256'],'initial_state':dict(self.runtime.states[self.device]),
            'asset_external_efforts_at_start':effort.tolist(),
            'thread_model':self.runtime.profile['plate']['thread_model'] if self.item['kind']=='plate'else None}
        try:
            if self.item['kind']=='selector':
                if target_deg not in self.item['detents_deg']:raise ValueError('该旋钮没有此档位')
                result['phases'].append({'selector_deg':self.rotate('selector_turn',float(target_deg))})
            elif self.item['kind']=='plate':
                p=self.runtime.profile['plate'];released=(p['release_turns']+.15)*360
                if action=='plate_out':
                    for joint in ('upper_turn','lower_turn'):result['phases'].append({joint:self.rotate(joint,released)})
                    self.runtime.step(0.)
                    if not self.runtime.states[self.device]['unlocked']:raise RuntimeError('上下螺母尚未解除联锁')
                    result['phases'].append({'bridge_deg':self.rotate('bridge_swing',p['swing_deg'])})
                else:
                    result['phases'].append({'bridge_deg':self.rotate('bridge_swing',0.)})
                    for joint in ('upper_turn','lower_turn'):result['phases'].append({joint:self.rotate(joint,0.)})
            else:raise ValueError('仅接旋钮和压板')
            self._move_arm(saved,settle=180);self.runtime.step(0.)
            state=self.runtime.states[self.device]
            result['pass']=bool(state['settled'] and abs(math.degrees(state['angle_rad'])-target_deg)<3.) if self.item['kind']=='selector' else bool(state['out'] if action=='plate_out'else state['connected'])
            result['final_state']=dict(state)
            return result
        except Exception as error:
            self.recovery_required=bool(self.grasped or getattr(self,'contact_total',0))
            result['error']=str(error);result['recovery_required']=self.recovery_required
            self._hold_arm();raise
        finally:
            self._set_arm_velocity(np.zeros(6));self.subscription=None
            result['contact_events']=self.events;result['rotation_samples']=len(self.records)
            self.write('result.json',result)
