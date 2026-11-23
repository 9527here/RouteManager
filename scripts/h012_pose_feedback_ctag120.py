"""CTAG2F120完整行程的真实PhysX位姿与解析网格开口反馈；随USD持久化。"""


def setup(db):
    import json
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import JointState
    state = db.per_instance_state
    topics=json.loads(db.inputs.topicsJson)
    state.sides = tuple(topics)
    # 新版120mm几何标定内嵌USD；旧资产继续使用其原标定表，不自动改变旧任务。
    stroke_json = getattr(db.inputs, 'gripperModelJson', '')
    state.stroke_model = json.loads(stroke_json) if stroke_json else None
    if not rclpy.ok():
        rclpy.init()
    state.ros_node = rclpy.create_node('h012_sim_pose_feedback_' + str(db.inputs.identity),
        parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    state.publishers = {(side, kind): state.ros_node.create_publisher(
        PoseStamped, topics[side][kind+'_pose'], qos)
        for side in state.sides for kind in ['flange','tcp']}
    state.pose_type = PoseStamped
    state.joint_type = JointState
    state.gripper_publishers = {side:state.ros_node.create_publisher(JointState,
        topics[side]['gripper_joint_state'],qos) for side in state.sides}
    state.tensor_art_view = None
    state.sim_view_owner = None


def compute(db):
    import math
    import numpy as np
    import rclpy
    from isaacsim.core.simulation_manager import SimulationManager
    state = db.per_instance_state
    rclpy.spin_once(state.ros_node,timeout_sec=0.)
    sim=SimulationManager.get_physics_sim_view()
    if sim is None:return True
    if state.tensor_art_view is None or state.sim_view_owner is not sim:
        state.sim_view_owner=sim
        state.tensor_art_view=sim.create_articulation_view(str(db.inputs.articulationPath))
        state.body_index={n:i for i,n in enumerate(state.tensor_art_view.shared_metatype.link_names)}
        state.gripper_index={side:list(state.tensor_art_view.shared_metatype.dof_names).index(side+'_gripper_joint') for side in state.sides}
    poses = np.asarray(state.tensor_art_view.get_link_transforms())[0]
    joints = np.asarray(state.tensor_art_view.get_dof_positions()).reshape(-1)
    if not np.isfinite(poses).all():
        # 不用目标回显或全零数据掩盖失效；消费者可通过消息新鲜度判断。
        return True
    def product(a,b):
        av,bv=np.array(a[:3]),np.array(b[:3])
        return np.r_[a[3]*bv+b[3]*av+np.cross(av,bv), a[3]*b[3]-np.dot(av,bv)]
    t=float(db.inputs.time);sec=int(math.floor(t));ns=int(round((t-sec)*1e9))
    if ns>=1000000000:sec+=1;ns-=1000000000
    for side in state.sides:
        base=poses[state.body_index[side+'_arm_base_link']]
        end=poses[state.body_index[side+'_arm_6_link']]
        qb=base[3:]/np.linalg.norm(base[3:]);qe=end[3:]/np.linalg.norm(end[3:]);inverse=np.r_[-qb[:3],qb[3]]
        delta=end[:3]-base[:3]
        q=product(inverse,qe);q=q/np.linalg.norm(q)
        rotated=product(product(inverse,np.r_[delta,0.]),qb)[:3]
        # 本资产经JSON记录核定标定TCP=法兰；不是未知的指垫抓取TCP。
        for kind in ['flange','tcp']:
            msg=state.pose_type();msg.header.frame_id=side+'_arm_base_link'
            msg.header.stamp.sec=sec;msg.header.stamp.nanosec=ns
            msg.pose.position.x=float(rotated[0]);msg.pose.position.y=float(rotated[1]);msg.pose.position.z=float(rotated[2])
            msg.pose.orientation.x=float(q[0]);msg.pose.orientation.y=float(q[1]);msg.pose.orientation.z=float(q[2]);msg.pose.orientation.w=float(q[3])
            state.publishers[(side,kind)].publish(msg)
        angle=float(joints[state.gripper_index[side]])
        if math.isfinite(angle):
            if state.stroke_model:
                model=state.stroke_model
                width=float(model['c_m']+model['a_m']*math.cos(angle)+model['b_m']*math.sin(angle))
            else:
                width=float(np.interp(angle,np.arange(8)*.1,
                    np.array([2.53,15.,27.96,40.83,53.41,65.64,77.31,88.23])*.001-.002))
            m=state.joint_type();m.header.stamp.sec=sec;m.header.stamp.nanosec=ns
            m.header.frame_id=side+'_gripper_link';m.name=['gripper'];m.position=[width]
            state.gripper_publishers[side].publish(m)
    return True


def cleanup(db):
    state=db.per_instance_state
    if hasattr(state,'ros_node'):
        state.ros_node.destroy_node()
