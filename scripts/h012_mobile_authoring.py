"""给已验H012 ROS2资产增加自由底盘、嵌入舵轮控制和里程计；构建时运行。"""
import json,math
from pathlib import Path


def measure_modules(stage):
    import numpy as np
    from pxr import Usd,UsdGeom,UsdPhysics,Gf
    root=stage.GetDefaultPrim();cache=UsdGeom.XformCache();base=next(p for p in Usd.PrimRange(root) if p.GetName()=='base_link' and p.HasAPI(UsdPhysics.RigidBodyAPI));base_world=np.asarray(cache.GetLocalToWorldTransform(base)).T
    joints={p.GetName():p for p in Usd.PrimRange(root) if p.IsA(UsdPhysics.RevoluteJoint)};modules=[]
    def frame(j):
        p=UsdPhysics.Joint(j);parent=stage.GetPrimAtPath(p.GetBody0Rel().GetTargets()[0]);world=np.asarray(cache.GetLocalToWorldTransform(parent)).T;q=p.GetLocalRot0Attr().Get();r=np.asarray(Gf.Matrix3d(Gf.Quatd(q.GetReal(),Gf.Vec3d(q.GetImaginary())))).T
        origin=world[:3,:3]@p.GetLocalPos0Attr().Get()+world[:3,3];axis=world[:3,:3]@r@np.eye(3)['XYZ'.index(j.GetAttribute('physics:axis').Get())]
        return origin,axis
    for name in ['front_left','front_right','rear_left','rear_right']:
        steer=joints['caster_'+name+'_joint'];wheel=joints[name+'_wheel_joint'];pivot,axis=frame(steer);centre,waxis=frame(wheel);assert np.allclose(axis,[0,0,-1],atol=1e-4)
        body=stage.GetPrimAtPath(UsdPhysics.Joint(wheel).GetBody1Rel().GetTargets()[0]);mesh=next(p for p in Usd.PrimRange(body) if p.IsA(UsdGeom.Mesh) and UsdGeom.Imageable(p).ComputeVisibility()!='invisible');m=UsdGeom.Mesh(mesh);t=np.asarray(cache.GetLocalToWorldTransform(mesh));v=np.asarray(m.GetPointsAttr().Get())@t[:3,:3]+t[3,:3];rel=v-centre;radial=rel-(rel@waxis)[:,None]*waxis;radius=float(np.linalg.norm(radial,axis=1).max())
        # 轮轴坐标原点在侧盖基准面，不是轮胎接触圆心。用最外圈胎面
        # 轴向范围的中点定位滚动接触中心，避免把51mm轴端偏移当偏心距。
        norm=np.linalg.norm(radial,axis=1);annulus=rel[norm>=radius*.99];axial=annulus@waxis;axial_mid=float((axial.min()+axial.max())*.5);contact=centre+waxis*axial_mid
        modules.append({'name':name,'steering_joint':steer.GetName(),'wheel_joint':wheel.GetName(),'pivot_xy':pivot[:2].tolist(),'axle_joint_offset_xy':(centre-pivot)[:2].tolist(),'offset_xy':(contact-pivot)[:2].tolist(),'contact_center_source':'轮胎外圈99%半径点轴向范围中点','wheel_sign':float(waxis[1]),'radius_m':radius,'steering_axis_world':axis.tolist(),'wheel_axis_world':waxis.tolist(),'limits_rad':[math.radians(steer.GetAttribute('physics:lowerLimit').Get()),math.radians(steer.GetAttribute('physics:upperLimit').Get())]})
    home=dict(zip(root.GetAttribute('routeManager:homeJointNames').Get(),root.GetAttribute('routeManager:homeJointPositions').Get()))
    return {'modules':modules,'transport_arm_home':{n:q for n,q in home.items() if n.startswith(('left_arm_','right_arm_'))},'source':'当前USD实际关节轴、转轴位置与可见轮胎网格半径','drive_tuning_source':'参考包caster 50/2/20，wheel 0/30/40；仅仿真参考，非实机辨识'}


def enable_mobile_physics(stage):
    from pxr import Usd,UsdGeom,UsdPhysics,Sdf,Gf
    root=stage.GetDefaultPrim();anchor=stage.GetPrimAtPath(str(root.GetPath())+'/Physics/world_to_base_joint');anchor_path=str(anchor.GetPath()) if anchor else '';
    if anchor:
        # IsaacRobotAPI也登记了固定锚，删除实体后须同步清登记，避免悬空关系。
        registry=root.GetRelationship('isaac:physics:robotJoints')
        if registry:registry.SetTargets([t for t in registry.GetTargets() if t!=anchor.GetPath()])
        stage.RemovePrim(anchor.GetPath())
    bodies={p.GetName():p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)};base=bodies['base_link'];base.GetAttribute('newton:jointsAddMobility').Set(True)
    source=UsdPhysics.MassAPI(bodies['caster_front_right_link']);dest=UsdPhysics.MassAPI(bodies['caster_rear_right_link']);fixed={}
    for getter,creator in [('GetMassAttr','CreateMassAttr'),('GetDiagonalInertiaAttr','CreateDiagonalInertiaAttr'),('GetCenterOfMassAttr','CreateCenterOfMassAttr'),('GetPrincipalAxesAttr','CreatePrincipalAxesAttr')]:
        value=getattr(source,getter)().Get()
        if value is not None:getattr(dest,creator)().Set(value);fixed[getter]=str(value)
    for n in ['newton:inertia']:
        source_attr=bodies['caster_front_right_link'].GetAttribute(n)
        if source_attr:stage.GetPrimAtPath(bodies['caster_rear_right_link'].GetPath()).CreateAttribute(n,source_attr.GetTypeName(),custom=source_attr.IsCustom()).Set(source_attr.Get())
    bodies['caster_rear_right_link'].CreateAttribute('routeManager:massRepairSource',Sdf.ValueTypeNames.String,custom=True).Set('源CAD零质量/惯量；临时镜像同型前右舵轮参数，非实测质量辨识')
    for p in Usd.PrimRange(root):
        if not p.IsA(UsdPhysics.RevoluteJoint):continue
        if p.GetName().startswith('caster_'):stiff,damp,force=50.,2.,20.
        elif p.GetName().endswith('_wheel_joint'):stiff,damp,force=0.,30.,40.
        else:continue
        drive=UsdPhysics.DriveAPI(p,'angular');drive.GetStiffnessAttr().Set(stiff);drive.GetDampingAttr().Set(damp);drive.GetMaxForceAttr().Set(force);drive.GetTargetPositionAttr().Set(0.);drive.GetTargetVelocityAttr().Set(0.)
    root.GetAttribute('routeManager:baseMode').Set('mobile_swerve')
    root.CreateAttribute('routeManager:mobileSimulationReference',Sdf.ValueTypeNames.String,custom=True).Set('自由底盘；轮/舵驱动沿用参考包仿真参数；后右舵轮零质量按同型前右轮镜像修复；指令0.5秒超时停车，当前收臂姿态互锁')
    return {'removed_anchor':anchor_path,'mass_repair':fixed}


def add_mobile_graph(stage,config,script_source):
    import omni.graph.core as og
    import usdrt
    from pxr import Usd,UsdGeom,UsdPhysics,Sdf,Gf
    root=stage.GetDefaultPrim();rp=str(root.GetPath());graph=rp+'/ROS2/Graph';base=next(p for p in Usd.PrimRange(root) if p.GetName()=='base_link' and p.HasAPI(UsdPhysics.RigidBodyAPI));odom=None
    og.Controller.set(og.Controller.attribute(graph+'/ReadTransforms.inputs:parentPrim'),[usdrt.Sdf.Path(str(base.GetPath()))],update_usd=True)
    nodes=[('DriveControlRate','isaacsim.core.nodes.IsaacSimulationGate'),('DriveState','isaacsim.sensors.physics.IsaacReadJointState'),('VelocityCommand','isaacsim.ros2.bridge.ROS2SubscribeTwist'),('CommandLatch','omni.graph.scriptnode.ScriptNode'),('DriveOdometry','isaacsim.core.nodes.IsaacComputeOdometry'),('DriveController','omni.graph.scriptnode.ScriptNode'),('SteeringDrive','isaacsim.core.nodes.IsaacArticulationController'),('RollingDrive','isaacsim.core.nodes.IsaacArticulationController'),('DriveOdomRate','isaacsim.core.nodes.IsaacSimulationGate'),('OdometryPublisher','isaacsim.ros2.bridge.ROS2PublishOdometry'),('DriveStatus','isaacsim.ros2.bridge.ROS2Publisher')]
    og.Controller.edit(graph,{og.Controller.Keys.CREATE_NODES:nodes})
    double=og.Type(og.BaseDataType.DOUBLE);array=og.Type(og.BaseDataType.DOUBLE,1,1);vector=og.Controller.attribute(graph+'/VelocityCommand.outputs:linearVelocity').get_resolved_type();quat=og.Controller.attribute(graph+'/DriveOdometry.outputs:orientation').get_resolved_type();tokens=og.Type(og.BaseDataType.TOKEN,1,1);string=og.Controller.attribute(graph+'/VelocityCommand.inputs:topicName').get_resolved_type()
    def port(node,name,type_name):og.Controller.create_attribute(og.Controller.node(graph+'/'+node),name,type_name,og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT if name.startswith('inputs:') else og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT)
    for name,t in [('inputs:linearVelocity',vector),('inputs:angularVelocity',vector),('outputs:command',vector),('outputs:receivedTime',double)]:port('CommandLatch',name,t)
    for name,t in [('inputs:jointNames',tokens),('inputs:positions',array),('inputs:velocities',array),('inputs:orientation',quat),('inputs:position',vector),('inputs:time',double),('inputs:command',vector),('inputs:receivedTime',double),('inputs:configJson',string),('outputs:steerAngles',array),('outputs:wheelSpeeds',array),('outputs:status',og.Type(og.BaseDataType.TOKEN)),('outputs:phase',og.Type(og.BaseDataType.UINT))]:port('DriveController',name,t)
    latch='''import time, math

def setup(db):
    db.outputs.receivedTime=-1.e30
    db.outputs.command=[0.,0.,0.]

def compute(db):
    l=list(db.inputs.linearVelocity);a=list(db.inputs.angularVelocity)
    values=[l[0],l[1],a[2]]
    db.outputs.command=values if all(math.isfinite(v) for v in values) else [0.,0.,0.]
    db.outputs.receivedTime=time.monotonic() if all(math.isfinite(v) for v in values) else -1.e30
    return True
'''
    values=[('DriveControlRate.inputs:step',4),('StateRate.inputs:step',12),('DriveState.inputs:prim',[usdrt.Sdf.Path(str(base.GetPath()))]),('VelocityCommand.inputs:nodeNamespace',''),('VelocityCommand.inputs:topicName','cmd_vel'),('VelocityCommand.inputs:queueSize',1),('CommandLatch.inputs:script',latch),('DriveController.inputs:script',script_source),('DriveController.inputs:configJson',json.dumps(config,ensure_ascii=False)),('DriveOdometry.inputs:chassisPrim',[usdrt.Sdf.Path(str(base.GetPath()))]),('SteeringDrive.inputs:targetPrim',[usdrt.Sdf.Path(str(base.GetPath()))]),('SteeringDrive.inputs:jointNames',[m['steering_joint'] for m in config['modules']]),('RollingDrive.inputs:targetPrim',[usdrt.Sdf.Path(str(base.GetPath()))]),('RollingDrive.inputs:jointNames',[m['wheel_joint'] for m in config['modules']]),('DriveOdomRate.inputs:step',1),('OdometryPublisher.inputs:nodeNamespace',''),('OdometryPublisher.inputs:topicName','odom'),('OdometryPublisher.inputs:odomFrameId','odom'),('OdometryPublisher.inputs:chassisFrameId','base_link'),('DriveStatus.inputs:nodeNamespace','/rm65_robot/sim'),('DriveStatus.inputs:topicName','base/status'),('DriveStatus.inputs:messagePackage','std_msgs'),('DriveStatus.inputs:messageSubfolder','msg'),('DriveStatus.inputs:messageName','UInt32')]
    for field,value in [('messagePackage','std_msgs'),('messageSubfolder','msg'),('messageName','UInt32')]:og.Controller.set(og.Controller.attribute(graph+'/DriveStatus.inputs:'+field),value)
    links=[('PhysicsStep.outputs:step','DriveControlRate.inputs:execIn'),('DriveControlRate.outputs:execOut','DriveState.inputs:execIn'),('PhysicsStep.outputs:step','VelocityCommand.inputs:execIn'),('Context.outputs:context','VelocityCommand.inputs:context'),('VelocityCommand.outputs:execOut','CommandLatch.inputs:execIn'),('VelocityCommand.outputs:linearVelocity','CommandLatch.inputs:linearVelocity'),('VelocityCommand.outputs:angularVelocity','CommandLatch.inputs:angularVelocity'),('DriveState.outputs:execOut','DriveOdometry.inputs:execIn'),('DriveOdometry.outputs:execOut','DriveController.inputs:execIn'),('DriveState.outputs:jointNames','DriveController.inputs:jointNames'),('DriveState.outputs:jointPositions','DriveController.inputs:positions'),('DriveState.outputs:jointVelocities','DriveController.inputs:velocities'),('DriveOdometry.outputs:orientation','DriveController.inputs:orientation'),('DriveOdometry.outputs:position','DriveController.inputs:position'),('Time.outputs:simulationTime','DriveController.inputs:time'),('CommandLatch.outputs:command','DriveController.inputs:command'),('CommandLatch.outputs:receivedTime','DriveController.inputs:receivedTime'),('DriveController.outputs:execOut','SteeringDrive.inputs:execIn'),('DriveController.outputs:execOut','RollingDrive.inputs:execIn'),('DriveController.outputs:steerAngles','SteeringDrive.inputs:positionCommand'),('DriveController.outputs:wheelSpeeds','RollingDrive.inputs:velocityCommand'),('DriveOdometry.outputs:execOut','DriveOdomRate.inputs:execIn'),('DriveOdomRate.outputs:execOut','OdometryPublisher.inputs:execIn'),('Context.outputs:context','OdometryPublisher.inputs:context'),('Time.outputs:simulationTime','OdometryPublisher.inputs:timeStamp'),('DriveController.outputs:execOut','DriveStatus.inputs:execIn'),('Context.outputs:context','DriveStatus.inputs:context'),('DriveController.outputs:phase','DriveStatus.inputs:data')]
    for field in ['linearVelocity','angularVelocity','orientation','position']:links.append(('DriveOdometry.outputs:'+field,'OdometryPublisher.inputs:'+field))
    og.Controller.edit(graph,{og.Controller.Keys.CONNECT:[(graph+'/'+a,graph+'/'+b) for a,b in links],og.Controller.Keys.SET_VALUES:[(graph+'/'+a,v) for a,v in values]})
    og.Controller.disconnect(og.Controller.attribute(graph+'/PhysicsStep.outputs:step'),og.Controller.attribute(graph+'/ReadTransforms.inputs:execIn'),update_usd=True)
    og.Controller.connect(og.Controller.attribute(graph+'/DriveControlRate.outputs:execOut'),og.Controller.attribute(graph+'/ReadTransforms.inputs:execIn'),update_usd=True)
    tf_nodes=[('OdomBaseTF','isaacsim.ros2.bridge.ROS2PublishRawTransformTree')]+[('SkipRoot_'+f,'omni.graph.nodes.ArraySlice') for f in ['parentFrames','childFrames','translations','orientations']]
    og.Controller.edit(graph,{og.Controller.Keys.CREATE_NODES:tf_nodes})
    for field in ['parentFrames','childFrames','translations','orientations']:
        old=graph+'/ReadTransforms.outputs:'+field;dest=graph+'/Transforms.inputs:'+field
        og.Controller.disconnect(og.Controller.attribute(old),og.Controller.attribute(dest),update_usd=True)
        arr=graph+'/SkipRoot_'+field
        resolved=og.Controller.attribute(old).get_resolved_type()
        og.Controller.attribute(arr+'.inputs:array').set_resolved_type(resolved);og.Controller.attribute(arr+'.outputs:array').set_resolved_type(resolved)
        og.Controller.set(og.Controller.attribute(arr+'.inputs:start'),1,update_usd=True)
        og.Controller.connect(og.Controller.attribute(old),og.Controller.attribute(arr+'.inputs:array'),update_usd=True);og.Controller.connect(og.Controller.attribute(arr+'.outputs:array'),og.Controller.attribute(dest),update_usd=True)
    for key,value in [('nodeNamespace',''),('topicName','tf'),('parentFrameId','odom'),('childFrameId','base_link')]:og.Controller.set(og.Controller.attribute(graph+'/OdomBaseTF.inputs:'+key),value,update_usd=True)
    for a,b in [('DriveOdomRate.outputs:execOut','OdomBaseTF.inputs:execIn'),('Context.outputs:context','OdomBaseTF.inputs:context'),('Time.outputs:simulationTime','OdomBaseTF.inputs:timeStamp'),('DriveOdometry.outputs:position','OdomBaseTF.inputs:translation'),('DriveOdometry.outputs:orientation','OdomBaseTF.inputs:rotation')]:og.Controller.connect(og.Controller.attribute(graph+'/'+a),og.Controller.attribute(graph+'/'+b),update_usd=True)
    stage.GetPrimAtPath(graph+'/DriveController').SetDisplayName('四轮转向：停轮、对舵、行驶、超时停车')
    root.CreateAttribute('routeManager:mobileConfig',Sdf.ValueTypeNames.String,custom=True).Set(json.dumps(config,ensure_ascii=False))
    return {'cmd_vel':'/cmd_vel','odom':'/odom','status':'/rm65_robot/sim/base/status','script_nodes':['CommandLatch','DriveController'],'watchdog_wall_seconds':.5}


def attach_lidar(stage,profile_file,position=(-.3763,0.,.145)):
    import omni.graph.core as og
    import usdrt
    from pxr import Usd,Sdf,UsdGeom,Gf
    root=stage.GetDefaultPrim();rp=str(root.GetPath());graph=rp+'/ROS2/Graph';base=next(p for p in Usd.PrimRange(root) if p.GetName()=='base_link' and p.HasAttribute('physics:rigidBodyEnabled'))
    mount=UsdGeom.Xform.Define(stage,base.GetPath().AppendPath('Sensors/XT32Mount'));mount.AddTranslateOp().Set(Gf.Vec3d(*position));mount.AddRotateZOp().Set(180.)
    path=mount.GetPath().AppendChild('xt32_lidar_frame');profile=Usd.Stage.Open(str(profile_file));Sdf.CopySpec(profile.GetRootLayer(),profile.GetDefaultPrim().GetPath(),stage.GetRootLayer(),path)
    prim=stage.GetPrimAtPath(path);prim.CreateAttribute('routeManager:extrinsicsSource',Sdf.ValueTypeNames.String,custom=True).Set('按用户说明位于后部；按CAD后部圆形器件几何中心估计，非真机TF/标定；z参考光学窗口')
    prim.CreateAttribute('routeManager:calibrated',Sdf.ValueTypeNames.Bool,custom=True).Set(False)
    nodes=[('EnableLidar','omni.graph.nodes.ConstantBool'),('LidarRender','isaacsim.core.nodes.IsaacCreateRenderProduct'),('LidarPoints','isaacsim.ros2.bridge.ROS2RtxLidarHelper'),('LidarTF','isaacsim.ros2.bridge.ROS2PublishRawTransformTree')]
    values=[('EnableLidar.inputs:value',True),('LidarRender.inputs:cameraPrim',[usdrt.Sdf.Path(str(path))]),('LidarRender.inputs:width',1),('LidarRender.inputs:height',1),('LidarPoints.inputs:topicName','/lidar_points'),('LidarPoints.inputs:nodeNamespace',''),('LidarPoints.inputs:frameId','xt32_lidar_frame'),('LidarPoints.inputs:type','point_cloud'),('LidarPoints.inputs:fullScan',True),('LidarPoints.inputs:useSystemTime',False),('LidarPoints.inputs:resetSimulationTimeOnStop',True),('LidarTF.inputs:topicName','tf_static'),('LidarTF.inputs:nodeNamespace',''),('LidarTF.inputs:parentFrameId','base_link'),('LidarTF.inputs:childFrameId','xt32_lidar_frame'),('LidarTF.inputs:translation',list(position)),('LidarTF.inputs:rotation',[0.,0.,1.,0.]),('LidarTF.inputs:staticPublisher',True)]
    links=[('EnableLidar.inputs:value','LidarRender.inputs:enabled'),('EnableLidar.inputs:value','LidarPoints.inputs:enabled'),('Playback.outputs:tick','LidarRender.inputs:execIn'),('Playback.outputs:tick','LidarPoints.inputs:execIn'),('LidarRender.outputs:renderProductPath','LidarPoints.inputs:renderProductPath'),('Context.outputs:context','LidarPoints.inputs:context'),('Context.outputs:context','LidarTF.inputs:context'),('StateRate.outputs:execOut','LidarTF.inputs:execIn'),('Time.outputs:simulationTime','LidarTF.inputs:timeStamp')]
    og.Controller.edit(graph,{og.Controller.Keys.CREATE_NODES:nodes,og.Controller.Keys.CONNECT:[(graph+'/'+a,graph+'/'+b) for a,b in links],og.Controller.Keys.SET_VALUES:[(graph+'/'+a,v) for a,v in values]})
    stage.GetPrimAtPath(graph+'/EnableLidar').SetDisplayName('启用后置XT32激光点云')
    return {'prim':str(path),'position_base_m':list(position),'rotation_xyzw':[0.,0.,1.,0.],'calibrated':False,'source':'用户要求后部、CAD几何估计','topic':'/lidar_points','frame':'xt32_lidar_frame','channels':32,'scan_rate_hz':10,'runtime_external_assets':0}


def create_demo_scene(output,model_file,physics_hz=60):
    from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,UsdLux,UsdShade,Gf,Sdf
    stage=Usd.Stage.CreateInMemory();world=stage.DefinePrim('/World','Xform');stage.SetDefaultPrim(world);stage.SetStartTimeCode(0.);stage.SetEndTimeCode(1000000.);stage.SetTimeCodesPerSecond(60.);UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z')
    robot=stage.DefinePrim('/World/H012Mobile','Xform');robot.GetReferences().AddReference(model_file)
    scene=UsdPhysics.Scene.Define(stage,'/World/PhysicsScene');scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1));scene.CreateGravityMagnitudeAttr(9.81);px=PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim());px.CreateTimeStepsPerSecondAttr(physics_hz);px.CreateSolverTypeAttr('TGS');px.CreateEnableStabilizationAttr(True);px.CreateEnableCCDAttr(True)
    floor=UsdGeom.Cube.Define(stage,'/World/Floor');floor.CreateSizeAttr(1.);floor.CreateDisplayColorAttr([Gf.Vec3f(.4,.42,.44)]);xf=UsdGeom.Xformable(floor);xf.AddTranslateOp().Set(Gf.Vec3d(0,0,-.05));xf.AddScaleOp().Set(Gf.Vec3f(50,50,.1));UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    material=UsdPhysics.MaterialAPI.Apply(stage.DefinePrim('/World/FloorContact','Material'));material.CreateStaticFrictionAttr(1.);material.CreateDynamicFrictionAttr(.8);material.CreateRestitutionAttr(0.);UsdShade.MaterialBindingAPI.Apply(floor.GetPrim()).Bind(UsdShade.Material(material.GetPrim()),materialPurpose='physics')
    stage.OverridePrim('/World/H012Mobile/ROS2/Graph/DriveControlRate').CreateAttribute('inputs:step',Sdf.ValueTypeNames.UInt,custom=True).Set(max(1,int(physics_hz/60)))
    stage.OverridePrim('/World/H012Mobile/ROS2/Graph/StateRate').CreateAttribute('inputs:step',Sdf.ValueTypeNames.UInt,custom=True).Set(max(1,int(physics_hz/20)))
    dome=UsdLux.DomeLight.Define(stage,'/World/Dome');dome.CreateIntensityAttr(800.)
    sun=UsdLux.DistantLight.Define(stage,'/World/Sun');sun.CreateIntensityAttr(800.);UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(25,-35,-35))
    stage.GetRootLayer().Export(str(output),args={'format':'usdc'})
