"""用实际指垫覆盖区域求夹宽与对中；只发机器人指令，不驱动物体。"""
import json,math
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from l3_grasp_geometry import clip_plane

def measured_support(contact,body,vertices):
    table=contact.executor._link_pose_table();fp,fq=table['right_gripper_base_link'];R=Rotation.from_quat(fq,scalar_first=True).as_matrix()
    pads=[]
    for source in contact.pad_sources:
        p,q=table[source['body'].rsplit('/',1)[-1]]
        world=np.asarray(source['support_vertices_local_m'])@Rotation.from_quat(q,scalar_first=True).as_matrix().T+p
        pads.append((world-fp)@R)
    p,q=contact.probe._pose(body);B=Rotation.from_quat([q.GetReal(),*q.GetImaginary()],scalar_first=True).as_matrix()
    points=(np.asarray(vertices)@B.T+p-fp)@R;faces=ConvexHull(points).simplices
    for axis in (1,2):
        low=max(v[:,axis].min()for v in pads);high=min(v[:,axis].max()for v in pads)
        if high<=low:raise RuntimeError('双指垫覆盖区不重叠')
        points,faces=clip_plane(points,faces,np.eye(3)[axis],low,True)
        points,faces=clip_plane(points,faces,np.eye(3)[axis],high,False)
    jaw=pads[1].mean(0)-pads[0].mean(0);jaw/=np.linalg.norm(jaw)
    low=float(np.min(points@jaw));high=float(np.max(points@jaw));width=(high-low)*1000.
    # 指垫内面为凸体支撑面；投影只在和目标实际重叠的轴向段读取。
    pad_faces=[]
    for i,points_pad in enumerate(pads):
        f=ConvexHull(points_pad).simplices;v=points_pad
        for axis in (1,2):
            v,f=clip_plane(v,f,np.eye(3)[axis],points[:,axis].min(),True)
            v,f=clip_plane(v,f,np.eye(3)[axis],points[:,axis].max(),False)
        pad_faces.append(float(np.max(v@jaw)if i==0 else np.min(v@jaw)))
    delta=.5*(low+high)-.5*sum(pad_faces)
    return {'width_mm':width,'center_error_m':delta,'jaw_world':R@jaw,'flange_R':R}

def require_lower_handle_contacts(contacts):
    for event in contacts.get('events',[]):
        if event.get('normal_impulse_magnitude_Ns',0.)<=0.:continue
        colliders=event.get('colliders')or[]
        if any(path.endswith(('/GripCollisionDial','/GripCollisionBaseDisk'))for path in colliders):
            raise RuntimeError('指垫接触到了圆盘或底座，不能当作把手夹持')


def close_loaded(contact,body,vertices,prefix='grasp'):
    from valve_feedback import _contacts
    from valve_runtime import _load_bearing_pads
    from l3_manipulation import L3Manipulation
    executor=contact.executor;r=executor.articulation;v=r._physics_view
    dt=float(executor.world.get_rendering_dt());policy=[];stable=0.;wakes=0
    def wake():
        nonlocal wakes
        before=np.asarray(v.get_dof_velocity_targets()).copy()
        v.set_dof_velocities(np.asarray(v.get_dof_velocities()).copy(),np.array([0],np.uint32));wakes+=1
        if not np.array_equal(before,np.asarray(v.get_dof_velocity_targets())):raise RuntimeError('唤醒改变了驱动速度目标')
    initial=_contacts(contact.probe.stage,body,executor.robot_prim_path)
    if len(initial['pad_report_apis'])!=2 or not all(initial['pad_report_apis'].values()):
        raise RuntimeError('双指垫接触报告未配置，不能把缺少报告当作空夹')
    wake()
    support=measured_support(contact,body,vertices)
    if abs(support['center_error_m'])>.003:raise RuntimeError('夹持横向偏心超过3毫米，拒绝盲目收紧')
    # 只按几何实测偏心补一次对中，保持原0.5mm挤压预算。
    if abs(support['center_error_m'])>.00008:
        tcp,tcp_local,R,_,_=L3Manipulation.pad_measure(contact)
        point=tcp+support['jaw_world']*support['center_error_m']
        chain,q,A,base,limits,names=contact._kinematics()
        goal=contact._solve_pose(chain,A,base,limits,point-R@tcp_local,R,q)
        contact._move_arm(goal,settle=120)
    import arm_kin
    chain,seed,A,base,limits,names=contact._kinematics()
    all_names=list(r.dof_names);targets=np.asarray(v.get_dof_position_targets()).reshape(-1)
    reference_q=targets[[all_names.index(n)for n in names]]
    reference_p,reference_R=arm_kin.ee_world(chain,reference_q,A,base)
    reference_jaw=reference_R[:,0].copy()
    command=float(contact._state()['sides']['right']['gripper']['position'])
    preload=None;touch_gap=None;balance=0.
    joint=getattr(contact,'joint','')
    force_goal=8. if joint in ('upper_turn','lower_turn') else 5. if hasattr(contact,'runtime') else 1.
    for frame in range(int(10/dt)):
        c=_contacts(contact.probe.stage,body,executor.robot_prim_path)
        loaded=all(_load_bearing_pads(c))
        left,right=c['left_pad_load_bearing'],c['right_pad_load_bearing']
        if loaded and preload is None:
            touch_gap=L3Manipulation.pad_measure(contact)[3]
            preload=command
        # 实测触觉对中，不通过加大夹爪力矩或忽略单侧空夹获取成功。
        unilateral=max(c['left_pad_normal_impulse_Ns'],c['right_pad_normal_impulse_Ns'])/executor.world.get_physics_dt()
        if not loaded and unilateral>20.:raise RuntimeError('单侧夹持载荷超过20N仿真参考，停止收紧')
        if left!=right and frame%6==5:
            step=.00015*(1. if right else -1.)
            if abs(balance+step)<=.0015:
                current_support=measured_support(contact,body,vertices)
                tcp,tcp_local,R,_,_=L3Manipulation.pad_measure(contact)
                chain,q,A,base,limits,names=contact._kinematics()
                goal=contact._solve_pose(chain,A,base,limits,reference_p+reference_jaw*(balance+step),reference_R,q)
                contact._move_arm(goal,settle=30);balance+=step
        left_force=c['left_pad_normal_impulse_Ns']/executor.world.get_physics_dt()
        right_force=c['right_pad_normal_impulse_Ns']/executor.world.get_physics_dt()
        depth=[]
        for event in c.get('events',[]):
            for sample in event.get('samples',[]):
                if sample.get('normal_impulse_magnitude_Ns',0)>0:depth.append(max(0.,-float(sample['separation_m'])))
        if sum(sorted(depth,reverse=True)[:2])>.0005:
            raise RuntimeError('接触压入量超过0.5毫米参考预算，已停止')
        if min(left_force,right_force)<force_goal:command=max(1.,command-60*dt)
        executor.set_gripper_position(side='right',position=command)
        contact._contact_step();c=_contacts(contact.probe.stage,body,executor.robot_prim_path)
        loaded=all(_load_bearing_pads(c))
        require_lower_handle_contacts(c)
        stable=stable+dt if loaded and min(c['left_pad_normal_impulse_Ns'],c['right_pad_normal_impulse_Ns'])/executor.world.get_physics_dt()>=force_goal else 0.
        policy.append({'frame':frame,'command':command,'touch_preload_bound':preload,'balance_m':balance,
                       'both_loaded':loaded,'left_Ns':c['left_pad_normal_impulse_Ns'],'right_Ns':c['right_pad_normal_impulse_Ns']})
        if stable>=.15:
            contact.write(prefix+'_loaded.json',{'pass':True,'records':policy,'contacts':c,
                'normal_force_goal_reference_N':force_goal,'penetration_budget_mm':.5,'opening_at_first_dual_contact_mm':touch_gap});return
    contact.write(prefix+'_loaded_failure.json',{'records':policy,'contacts':c})
    raise RuntimeError('未建立连续双侧承载，已停止')
