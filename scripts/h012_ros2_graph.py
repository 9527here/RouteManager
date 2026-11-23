"""把H012基础ROS2通信写成原生OmniGraph；打开USD不依赖RouteManager或脚本节点。"""
import math

NAMESPACE = '/rm65_robot/sim'
# 当前机构0～0.7rad对应的内侧开口标定；输入用米，不把距离当弧度。
SEP_MM = [2.53,15.00,27.96,40.83,53.41,65.64,77.31,88.23]
OPENINGS_M = [(v-2.)/1000. for v in SEP_MM]


def build(stage, native_dof_names):
    import numpy as np
    import omni.graph.core as og
    import usdrt
    from scipy.spatial.transform import Rotation
    from pxr import Usd,UsdGeom,UsdPhysics,Gf,Sdf
    root=stage.GetDefaultPrim();rootpath=str(root.GetPath());art=next(p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    path=rootpath+'/ROS2/Graph';stage.DefinePrim(rootpath+'/ROS2','Scope')
    nodes=[];values=[];links=[];topics=[]
    def node(name,type_name,**inputs):
        nodes.append((name,type_name));values.extend((name+'.inputs:'+k,v) for k,v in inputs.items());return name
    def link(a,b):links.append((a,b))
    def ros(name,type_name,topic,namespace=NAMESPACE,**inputs):
        node(name,'isaacsim.ros2.bridge.'+type_name,nodeNamespace=namespace,topicName=topic,**inputs)
        link('Context.outputs:context',name+'.inputs:context');topics.append({'node':name,'topic':namespace.rstrip('/')+'/'+topic,'type':type_name});return name
    node('Context','isaacsim.ros2.bridge.ROS2Context',domain_id=58,useDomainIDEnvVar=True)
    node('PhysicsStep','isaacsim.core.nodes.OnPhysicsStep');node('Playback','omni.graph.action.OnPlaybackTick')
    node('Time','isaacsim.core.nodes.IsaacReadSimulationTime',resetOnStop=True)
    node('StateRate','isaacsim.core.nodes.IsaacSimulationGate',step=4)
    link('PhysicsStep.outputs:step','StateRate.inputs:execIn')
    ros('Clock','ROS2PublishClock','clock',namespace='')
    link('PhysicsStep.outputs:step','Clock.inputs:execIn');link('Time.outputs:simulationTime','Clock.inputs:timeStamp')
    state_all=node('State','isaacsim.sensors.physics.IsaacReadJointState',prim=[usdrt.Sdf.Path(str(art.GetPath()))])
    link('StateRate.outputs:execOut','State.inputs:execIn')
    ros('JointStates','ROS2PublishJointState','joint_states')
    link('State.outputs:execOut','JointStates.inputs:execIn')
    for field in ['jointNames','jointPositions','jointVelocities','jointEfforts','jointDofTypes','stageMetersPerUnit','sensorTime']:link('State.outputs:'+field,'JointStates.inputs:'+field)
    link('Time.outputs:simulationTime','JointStates.inputs:timeStamp')
    node('ReadTransforms','isaacsim.core.nodes.IsaacComputeTransformTree',targetPrims=[usdrt.Sdf.Path(str(art.GetPath()))])
    ros('Transforms','ROS2PublishTransformTree','tf',namespace='')
    link('PhysicsStep.outputs:step','ReadTransforms.inputs:execIn');link('ReadTransforms.outputs:execOut','Transforms.inputs:execIn')
    for field in ['parentFrames','childFrames','translations','orientations']:link('ReadTransforms.outputs:'+field,'Transforms.inputs:'+field)
    link('Time.outputs:simulationTime','Transforms.inputs:timeStamp')
    names=set(root.GetAttribute('routeManager:homeJointNames').Get())
    groups={'left_arm':[f'left_arm_{i}_joint' for i in range(1,7)],'right_arm':[f'right_arm_{i}_joint' for i in range(1,7)],'lift':['lift_joint'],'waist':['torso_pitch_joint'],'head':['head_yaw_joint','head_pitch_joint'],'chest_camera':['chest_camera_pitch_joint']}
    for side in ['left','right']:groups[side+'_gripper']=[side+'_gripper_joint']
    for group,joints in groups.items():
        if not set(joints)<=names:continue
        pub=ros('Feedback_'+group,'ROS2PublishJointState',group+'/feedback/joint_states',jointNames=joints,jointDofTypes=[1 if j=='lift_joint' else 0 for j in joints],stageMetersPerUnit=1.)
        for field,stem in [('jointPositions','Read_'),('jointVelocities','Velocity_'),('jointEfforts','Effort_')]:
            array=node(stem+group,'omni.graph.nodes.ConstructArray',arraySize=len(joints),arrayType='double[]')
            for i,joint in enumerate(joints):
                finder=node(stem+group+'_'+str(i)+'_Name','omni.graph.nodes.ArrayFindValue',value=joint);link('State.outputs:jointNames',finder+'.inputs:array')
                element=node(stem+group+'_'+str(i),'omni.graph.nodes.ArrayIndex');link(finder+'.outputs:index',element+'.inputs:index')
                link('State.outputs:'+field,element+'.inputs:array');link(element+'.outputs:value',array+'.inputs:input'+str(i))
            link(array+'.outputs:array',pub+'.inputs:'+field)
        link('State.outputs:execOut',pub+'.inputs:execIn');link('Time.outputs:simulationTime',pub+'.inputs:timeStamp')
        # JointState显式name支持子集和顺序调整；只接位置，速度/力矩保持原驱动语义。
        sub=ros('Command_'+group,'ROS2SubscribeJointState',group+'/control/joint_states',queueSize=1)
        ctrl=node('Drive_'+group,'isaacsim.core.nodes.IsaacArticulationController',targetPrim=[usdrt.Sdf.Path(str(art.GetPath()))])
        link('PhysicsStep.outputs:step',sub+'.inputs:execIn');link(sub+'.outputs:execOut',ctrl+'.inputs:execIn');link(sub+'.outputs:jointNames',ctrl+'.inputs:jointNames');link(sub+'.outputs:positionCommand',ctrl+'.inputs:positionCommand')
    for side in ['left','right']:
        sub=ros('Gripper_'+side,'ROS2SubscribeJointState',side+'_arm/control/gripper',queueSize=1)
        link('PhysicsStep.outputs:step',sub+'.inputs:execIn')
        element=node('GripperValue_'+side,'omni.graph.nodes.ArrayIndex',index=0);link(sub+'.outputs:positionCommand',element+'.inputs:array')
        source=element+'.outputs:value';terms=[]
        for i in range(7):
            prefix='Curve_'+side+'_'+str(i)
            subtract=node(prefix+'_Subtract','omni.graph.nodes.Subtract',b=float(OPENINGS_M[i]));link(source,subtract+'.inputs:a')
            clamp=node(prefix+'_Clamp','omni.graph.nodes.Clamp',lower=0.,upper=float(OPENINGS_M[i+1]-OPENINGS_M[i]));link(subtract+'.outputs:difference',clamp+'.inputs:input')
            multiply=node(prefix+'_Multiply','omni.graph.nodes.Multiply',b=.1/float(OPENINGS_M[i+1]-OPENINGS_M[i]));link(clamp+'.outputs:result',multiply+'.inputs:a');terms.append(multiply+'.outputs:product')
        total=terms[0]
        for i,term in enumerate(terms[1:]):
            add=node('CurveSum_'+side+'_'+str(i),'omni.graph.nodes.Add');link(total,add+'.inputs:a');link(term,add+'.inputs:b');total=add+'.outputs:sum'
        array=node('GripperAngle_'+side,'omni.graph.nodes.ConstructArray',arraySize=1,arrayType='double[]');link(total,array+'.inputs:input0')
        ctrl=node('GripperDrive_'+side,'isaacsim.core.nodes.IsaacArticulationController',targetPrim=[usdrt.Sdf.Path(str(art.GetPath()))],jointNames=[side+'_gripper_joint'])
        link(sub+'.outputs:execOut',ctrl+'.inputs:execIn');link(array+'.outputs:array',ctrl+'.inputs:positionCommand')
    for side in ['left','right']:
        source='Read_'+side+'_gripper.outputs:array'
        element=node('MeasuredAngle_'+side,'omni.graph.nodes.ArrayIndex',index=0);link(source,element+'.inputs:array');terms=[]
        for i in range(7):
            prefix='Opening_'+side+'_'+str(i)
            subtract=node(prefix+'_Subtract','omni.graph.nodes.Subtract',b=.1*i);link(element+'.outputs:value',subtract+'.inputs:a')
            clamp=node(prefix+'_Clamp','omni.graph.nodes.Clamp',lower=0.,upper=.1);link(subtract+'.outputs:difference',clamp+'.inputs:input')
            mult=node(prefix+'_Multiply','omni.graph.nodes.Multiply',b=(OPENINGS_M[i+1]-OPENINGS_M[i])/.1);link(clamp+'.outputs:result',mult+'.inputs:a');terms.append(mult+'.outputs:product')
        offset=node('OpeningOffset_'+side,'omni.graph.nodes.Add',b=OPENINGS_M[0]);link(terms[0],offset+'.inputs:a');total=offset+'.outputs:sum'
        for i,term in enumerate(terms[1:]):
            add=node('OpeningSum_'+side+'_'+str(i),'omni.graph.nodes.Add');link(total,add+'.inputs:a');link(term,add+'.inputs:b');total=add+'.outputs:sum'
        array=node('OpeningArray_'+side,'omni.graph.nodes.ConstructArray',arraySize=1,arrayType='double[]');link(total,array+'.inputs:input0')
        pub=ros('OpeningFeedback_'+side,'ROS2Publisher',side+'_arm/feedback/gripper_opening',messagePackage='std_msgs',messageSubfolder='msg',messageName='Float64')
        link('State.outputs:execOut',pub+'.inputs:execIn');link(total,pub+'.inputs:data')
    cameras=[];cache=UsdGeom.XformCache()
    for p in Usd.PrimRange(root):
        if not p.IsA(UsdGeom.Camera):continue
        camera=UsdGeom.Camera(p);role=p.GetAttribute('routeManager:role').Get();w,h=map(int,p.GetAttribute('routeManager:resolution').Get());name=p.GetName();mount=p.GetRelationship('routeManager:mountBody').GetTargets()[0];body=stage.GetPrimAtPath(mount)
        frame=p.GetAttribute('routeManager:rosOpticalFrame').Get() if p.HasAttribute('routeManager:rosOpticalFrame') else None
        frame=frame or name.replace('_rgb_camera','_color_optical_frame')
        local=np.asarray(cache.GetLocalToWorldTransform(p)*cache.GetLocalToWorldTransform(body).GetInverse()).T
        cv=np.eye(4);cv[:3,:3]=np.diag([1,-1,-1]);local=local@cv
        optical=UsdGeom.Xform.Define(stage,p.GetParent().GetPath().AppendChild(frame));optical.MakeMatrixXform().Set(Gf.Matrix4d(local.T.tolist()) if p.GetParent()==body else Gf.Matrix4d((np.asarray(cache.GetLocalToWorldTransform(p)).T@cv).T.tolist())*cache.GetLocalToWorldTransform(p.GetParent()).GetInverse())
        tf=ros('OpticalTF_'+role,'ROS2PublishRawTransformTree','tf_static',namespace='',parentFrameId=body.GetName(),childFrameId=frame,translation=local[:3,3].tolist(),rotation=Rotation.from_matrix(local[:3,:3]).as_quat().tolist(),staticPublisher=True)
        link('StateRate.outputs:execOut',tf+'.inputs:execIn');link('Time.outputs:simulationTime',tf+'.inputs:timeStamp')
        enabled=node('Enable_'+role,'omni.graph.nodes.ConstantBool',value=False)
        rp=node('Render_'+role,'isaacsim.core.nodes.IsaacCreateRenderProduct',cameraPrim=[usdrt.Sdf.Path(str(p.GetPath()))],width=w,height=h)
        link(enabled+'.inputs:value',rp+'.inputs:enabled');link('Playback.outputs:tick',rp+'.inputs:execIn')
        image=ros('Image_'+role,'ROS2CameraHelper',name+'/color/image_raw',frameId=frame,type='rgb',useSystemTime=False,resetSimulationTimeOnStop=True)
        link('Playback.outputs:tick',image+'.inputs:execIn');link(enabled+'.inputs:value',image+'.inputs:enabled');link(rp+'.outputs:renderProductPath',image+'.inputs:renderProductPath')
        model=p.GetAttribute('omni:lensdistortion:model').Get();k=[0.]*9;k[8]=1.;d=[]
        if model=='opencvPinhole':
            def a(n):return float(p.GetAttribute('omni:lensdistortion:opencvPinhole:'+n).Get())
            k=[a('fx'),0,a('cx'),0,a('fy'),a('cy'),0,0,1];d=[a(n) for n in ['k1','k2','p1','p2','k3']]
            dtype='plumb_bob'
            if p.HasAttribute('routeManager:cameraInfoD'):
                k=list(p.GetAttribute('routeManager:cameraInfoK').Get());d=list(p.GetAttribute('routeManager:cameraInfoD').Get());dtype='rational_polynomial'
        else:
            d=[float(p.GetAttribute('omni:lensdistortion:ftheta:k'+str(i)).Get()) for i in range(1,4)];dtype='ftheta_nominal_rad_per_pixel'
        projection=[k[0],0,k[2],0,0,k[4],k[5],0,0,0,1,0]
        info=ros('Info_'+role,'ROS2PublishCameraInfo',name+'/color/camera_info',frameId=frame,width=w,height=h,k=k,r=[1.,0,0,0,1,0,0,0,1],p=projection,projectionType=dtype,physicalDistortionModel=dtype,physicalDistortionCoefficients=d)
        link('StateRate.outputs:execOut',info+'.inputs:execIn');link('Time.outputs:simulationTime',info+'.inputs:timeStamp')
        p.CreateAttribute('omni:sensor:tickRate',Sdf.ValueTypeNames.Float).Set(15.)
        cameras.append({'name':name,'role':role,'model':p.GetAttribute('routeManager:model').Get(),'path':str(p.GetPath()),'mount':body.GetName(),'frame':frame,'resolution':[w,h],'k':k,'d':d,'distortion_model':dtype,'enable_node':path+'/'+enabled,'rgb_topic':NAMESPACE+'/'+name+'/color/image_raw','info_topic':NAMESPACE+'/'+name+'/color/camera_info'})
    og.Controller.edit({'graph_path':path,'evaluator_name':'execution','pipeline_stage':og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND},{og.Controller.Keys.CREATE_NODES:nodes})
    for name,t in nodes:
        if t=='omni.graph.nodes.ConstructArray':
            count=next(v for a,v in values if a==name+'.inputs:arraySize')
            og.Controller.set(og.Controller.attribute(path+'/'+name+'.inputs:arraySize'),count)
            for i in range(1,count):og.Controller.create_attribute(og.Controller.node(path+'/'+name),'inputs:input'+str(i),og.Type(og.BaseDataType.DOUBLE),og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT)
    # 数学节点是泛型端口，必须在赋值和连接前固化为double，USD会保存解析类型。
    scalar=og.Type(og.BaseDataType.DOUBLE);array_type=og.Type(og.BaseDataType.DOUBLE,1,1)
    math_ports={'Subtract':['inputs:a','inputs:b','outputs:difference'],'Clamp':['inputs:input','inputs:lower','inputs:upper','outputs:result'],'Multiply':['inputs:a','inputs:b','outputs:product'],'Add':['inputs:a','inputs:b','outputs:sum']}
    for name,t in nodes:
        tail=t.rsplit('.',1)[-1]
        for port in math_ports.get(tail,[]):og.Controller.attribute(path+'/'+name+'.'+port).set_resolved_type(scalar)
        if tail=='ArrayFindValue':
            og.Controller.attribute(path+'/'+name+'.inputs:array').set_resolved_type(og.Type(og.BaseDataType.TOKEN,1,1))
            og.Controller.attribute(path+'/'+name+'.inputs:value').set_resolved_type(og.Type(og.BaseDataType.TOKEN))
        if tail=='ArrayIndex':
            og.Controller.attribute(path+'/'+name+'.inputs:array').set_resolved_type(array_type)
            og.Controller.attribute(path+'/'+name+'.outputs:value').set_resolved_type(scalar)
        if tail=='ConstructArray':
            for i in range(next(v for a,v in values if a==name+'.inputs:arraySize')):og.Controller.attribute(path+'/'+name+'.inputs:input'+str(i)).set_resolved_type(scalar)
            og.Controller.attribute(path+'/'+name+'.outputs:array').set_resolved_type(array_type)
    for name,t in nodes:
        if t=='isaacsim.ros2.bridge.ROS2Publisher':
            for field,value in [('messagePackage','std_msgs'),('messageSubfolder','msg'),('messageName','Float64')]:og.Controller.set(og.Controller.attribute(path+'/'+name+'.inputs:'+field),value)
    og.Controller.edit(path,{og.Controller.Keys.CONNECT:[(path+'/'+a,path+'/'+b) for a,b in links],og.Controller.Keys.SET_VALUES:[(path+'/'+a,v) for a,v in values]})
    root.CreateAttribute('routeManager:ros2DofOrder',Sdf.ValueTypeNames.TokenArray,custom=True).Set(native_dof_names)
    root.CreateAttribute('routeManager:ros2Namespace',Sdf.ValueTypeNames.String,custom=True).Set(NAMESPACE)
    root.CreateAttribute('routeManager:ros2GripperCommand',Sdf.ValueTypeNames.String,custom=True).Set('sensor_msgs/JointState.position[0] opening in meters; hardware requested range 0..0.12; current official URDF 0..0.7rad reaches about0.08623m, saturates at asset limit with actual opening feedback')
    stage.GetPrimAtPath(path).SetDisplayName('ROS2话题与控制')
    for c in cameras:stage.GetPrimAtPath(c['enable_node']).SetDisplayName('启用'+c['name']+'彩色图像')
    return {'namespace':NAMESPACE,'graph':path,'node_count':len(nodes),'topics':topics,'cameras':cameras,'gripper_opening_m_knots':OPENINGS_M,'gripper_radian_knots':[.1*i for i in range(8)],'runtime_script_nodes':0,'groups':{k:v for k,v in groups.items() if set(v)<=names}}
