"""参考用户robot完整包补兼容话题；原生节点，夹爪旧话题保持rad，新话题保持m。"""

def add_compatibility(stage):
    import omni.graph.core as og
    import usdrt
    from pxr import Usd,UsdGeom,UsdPhysics,Sdf
    root=stage.GetDefaultPrim();rp=str(root.GetPath());graph=rp+'/ROS2/Graph';order=list(root.GetAttribute('routeManager:ros2DofOrder').Get());base=next(p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI));nodes=[];values=[];links=[];topics=[];arrays=[]
    def node(n,t,**args):nodes.append((n,t));values.extend((graph+'/'+n+'.inputs:'+k,v) for k,v in args.items());return n
    def link(a,b):links.append((graph+'/'+a,graph+'/'+b))
    def pub(n,topic,joints=None,rename=False):
        node(n,'isaacsim.ros2.bridge.ROS2PublishJointState',nodeNamespace='',topicName=topic,stageMetersPerUnit=1.)
        link('State.outputs:execOut',n+'.inputs:execIn');link('Context.outputs:context',n+'.inputs:context');link('Time.outputs:simulationTime',n+'.inputs:timeStamp');link('State.outputs:sensorTime',n+'.inputs:sensorTime');topics.append({'topic':topic,'direction':'publish','unit':'rad/m','type':'sensor_msgs/msg/JointState'})
        if joints is None:
            for field in ['jointNames','jointPositions','jointVelocities','jointEfforts','jointDofTypes']:link('State.outputs:'+field,n+'.inputs:'+field)
        else:
            names=[j.replace('_gripper_joint','_gripper_right_2_joint') if rename else j for j in joints];values.extend([(graph+'/'+n+'.inputs:jointNames',names),(graph+'/'+n+'.inputs:jointDofTypes',[1 if j=='lift_joint' else 0 for j in joints])])
            for field,stem in [('jointPositions','Position'),('jointVelocities','Velocity'),('jointEfforts','Effort')]:
                array=node(n+'_'+stem,'omni.graph.nodes.ConstructArray',arraySize=len(joints),arrayType='double[]');arrays.append((array,len(joints)))
                for i,joint in enumerate(joints):
                    finder=node(n+'_'+stem+'_'+str(i)+'_Name','omni.graph.nodes.ArrayFindValue',value=joint);link('State.outputs:jointNames',finder+'.inputs:array');element=node(n+'_'+stem+'_'+str(i),'omni.graph.nodes.ArrayIndex');link(finder+'.outputs:index',element+'.inputs:index');link('State.outputs:'+field,element+'.inputs:array');link(element+'.outputs:value',array+'.inputs:input'+str(i))
                link(array+'.outputs:array',n+'.inputs:'+field)
    pub('LegacyJointStates','/robot/sim/joint_states')
    for side in ['left','right']:
        joints=[j for j in order if j.startswith((side+'_arm_',side+'_gripper_'))];pub('LegacyState_'+side,'/robot/sim/driver/'+side+'_arm/joint_states',joints,True)
    for group,joints,topic in [('LeftArm',[f'left_arm_{i}_joint' for i in range(1,7)],'/robot/sim/driver/left_arm/joint_command'),('RightArm',[f'right_arm_{i}_joint' for i in range(1,7)],'/robot/sim/driver/right_arm/joint_command'),('Torso',['lift_joint','torso_pitch_joint'],'/robot/sim/driver/torso/joint_command'),('LeftGripper',['left_gripper_joint'],'/robot/sim/driver/left_arm/gripper_command'),('RightGripper',['right_gripper_joint'],'/robot/sim/driver/right_arm/gripper_command')]:
        if not set(joints)<=set(order):continue
        sub=node('LegacyCommand_'+group,'isaacsim.ros2.bridge.ROS2SubscribeJointState',nodeNamespace='',topicName=topic,queueSize=1)
        ctrl=node('LegacyDrive_'+group,'isaacsim.core.nodes.IsaacArticulationController',targetPrim=[usdrt.Sdf.Path(str(base.GetPath()))],jointNames=joints)
        link('PhysicsStep.outputs:step',sub+'.inputs:execIn');link('Context.outputs:context',sub+'.inputs:context');link(sub+'.outputs:execOut',ctrl+'.inputs:execIn');link(sub+'.outputs:positionCommand',ctrl+'.inputs:positionCommand');topics.append({'topic':topic,'direction':'subscribe','unit':'m/rad' if group=='Torso' else 'rad','type':'sensor_msgs/msg/JointState','joints':joints})
    camera_map={'head_camera':('head_camera/front','head_front_optical_frame'),'head_left_camera':('head_camera/left','head_left_optical_frame'),'head_right_camera':('head_camera/right','head_right_optical_frame'),'head_rear_camera':('head_camera/rear','head_rear_optical_frame'),'chest_camera':('chest_camera','chest_optical_frame'),'left_hand_camera':('left_hand_camera','arm_left_optical_frame'),'right_hand_camera':('right_hand_camera','arm_right_optical_frame')}
    cameras=[]
    for p in Usd.PrimRange(root):
        if not p.IsA(UsdGeom.Camera):continue
        role=p.GetAttribute('routeManager:role').Get();topic,frame=camera_map[role];modern=p.GetAttribute('routeManager:rosOpticalFrame').Get() if p.HasAttribute('routeManager:rosOpticalFrame') else p.GetName().replace('_rgb_camera','_color_optical_frame')
        name=node('LegacyOpticalAlias_'+role,'isaacsim.ros2.bridge.ROS2PublishRawTransformTree',nodeNamespace='',topicName='tf_static',parentFrameId=modern,childFrameId=frame,translation=[0.,0.,0.],rotation=[0.,0.,0.,1.],staticPublisher=True)
        link('StateRate.outputs:execOut',name+'.inputs:execIn');link('Context.outputs:context',name+'.inputs:context');link('Time.outputs:simulationTime',name+'.inputs:timeStamp')
        cameras.append({'role':role,'name':p.GetName(),'legacy_topic':'/robot/sim/'+topic+'/color/image_raw','legacy_info':'/robot/sim/'+topic+'/color/camera_info','legacy_frame':frame,'modern_frame':modern})
    og.Controller.edit(graph,{og.Controller.Keys.CREATE_NODES:nodes})
    scalar=og.Type(og.BaseDataType.DOUBLE);arraytype=og.Type(og.BaseDataType.DOUBLE,1,1)
    for n,count in arrays:
        og.Controller.set(og.Controller.attribute(graph+'/'+n+'.inputs:arraySize'),count)
        for i in range(1,count):og.Controller.create_attribute(og.Controller.node(graph+'/'+n),'inputs:input'+str(i),scalar,og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT)
        for i in range(count):og.Controller.attribute(graph+'/'+n+'.inputs:input'+str(i)).set_resolved_type(scalar)
        og.Controller.attribute(graph+'/'+n+'.outputs:array').set_resolved_type(arraytype)
    for n,t in nodes:
        if t=='omni.graph.nodes.ArrayFindValue':
            og.Controller.attribute(graph+'/'+n+'.inputs:array').set_resolved_type(og.Type(og.BaseDataType.TOKEN,1,1));og.Controller.attribute(graph+'/'+n+'.inputs:value').set_resolved_type(og.Type(og.BaseDataType.TOKEN))
        if t=='omni.graph.nodes.ArrayIndex':og.Controller.attribute(graph+'/'+n+'.inputs:array').set_resolved_type(arraytype);og.Controller.attribute(graph+'/'+n+'.outputs:value').set_resolved_type(scalar)
    og.Controller.edit(graph,{og.Controller.Keys.CONNECT:links,og.Controller.Keys.SET_VALUES:values})
    # 旧相机话题使用单独的强覆盖入口，初始化即生效，不依赖运行时切换。
    root.CreateAttribute('routeManager:legacyCompatibility',Sdf.ValueTypeNames.String,custom=True).Set('参考robot包/robot/sim/driver接口；旧gripper_command为单主动关节rad，新rm65/control/gripper为开口m。旧相机话题使用legacy覆盖入口。')
    return {'legacy_topics':topics,'camera_topics':cameras,'camera_mode':'legacy_overlay_entry','default_camera_mode':'actual_names','legacy_gripper_unit':'rad','canonical_gripper_unit':'m','feedback_primary_joint_alias':'left/right_gripper_joint -> left/right_gripper_right_2_joint'}


def create_legacy_camera_entry(output,base_file,robot_path,cameras):
    from pxr import Usd,Sdf,UsdGeom
    stage=Usd.Stage.CreateInMemory();UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z');stage.SetMetadata('kilogramsPerUnit',1.);stage.GetRootLayer().subLayerPaths=[base_file];stage.GetRootLayer().defaultPrim='World' if robot_path.startswith('/World/') else robot_path.split('/')[1];stage.SetStartTimeCode(0.);stage.SetEndTimeCode(1000000.);stage.SetTimeCodesPerSecond(60.)
    graph=robot_path+'/ROS2/Graph'
    for c in cameras:
        for prefix,key in [('Image_','legacy_topic'),('Info_','legacy_info')]:
            p=stage.OverridePrim(graph+'/'+prefix+c['role'])
            p.CreateAttribute('inputs:nodeNamespace',Sdf.ValueTypeNames.String,custom=True).Set('')
            p.CreateAttribute('inputs:topicName',Sdf.ValueTypeNames.String,custom=True).Set(c[key])
            p.CreateAttribute('inputs:frameId',Sdf.ValueTypeNames.String,custom=True).Set(c['legacy_frame'])
    stage.GetRootLayer().Export(str(output))
