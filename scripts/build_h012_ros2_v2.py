"""对已验官方RM65组合USD作者化设备桥v2；保持几何、物理、姿态及光学参数。"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import traceback


DEPTH_CAMERA_ROLES = {'head_camera', 'chest_camera', 'left_hand_camera', 'right_hand_camera'}
DEFAULT_CAMERA_ROLES = {'chest_camera', 'right_hand_camera'}


def add_aligned_depth(layer, graph_path, role):
    """共用 RGB 的渲染产品、光学系、时钟、QoS 和启用开关。"""
    from pxr import Sdf

    graph = Sdf.Path(graph_path)
    rgb = graph.AppendChild('Image_' + role)
    depth = graph.AppendChild('Depth_' + role)
    image = layer.GetPrimAtPath(rgb)
    if image.attributes['inputs:type'].default != 'rgb':
        raise ValueError(f'{rgb} 不是 RGB 图像发布节点')
    if not Sdf.CopySpec(layer, rgb, layer, depth):
        raise RuntimeError(f'无法复制相机节点 {rgb}')
    node = layer.GetPrimAtPath(depth)
    topic = role + '/depth/image_raw'
    node.attributes['inputs:type'].default = 'depth'
    node.attributes['inputs:topicName'].default = topic
    node.SetInfo('displayName', 'Depth_' + role)
    layer.GetPrimAtPath(graph.AppendChild('Enable_' + role)).SetInfo('displayName', role + ' 彩色与深度开关')
    return topic


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    shutil.copytree(a.source/'components',a.output/'components',dirs_exist_ok=True)
    for n in ['humanoid_robot.usd','humanoid_dual_arms.usd','run.sh']:
        shutil.copy2(a.source/n,a.output/n)
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True,'hide_ui':True,'width':1280,'height':720,
        'disable_viewport_updates':True,'extra_args':['--enable','isaacsim.ros2.bridge',
        '--enable','omni.graph.scriptnode','--/app/renderer/enabled=false',
        '--/exts/isaacsim.core.simulation_manager/default_engine=physx',
        '--/exts/isaacsim.physics.newton/auto_switch_on_startup=false']})
    try:
        author(a)
    except Exception:
        (a.output.parent/'work/v2_build_failure.txt').write_text(traceback.format_exc())
        raise
    finally:app.close()


def author(args):
    from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,Sdf
    import omni.usd
    import omni.graph.core as og
    import usdrt
    import numpy as np
    from h012_device_contract import DeviceTopics
    contract=DeviceTopics();scriptdir=Path(__file__).parent;reports={};ns=contract.root
    def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
    def qos(reliability='bestEffort',durability='volatile'):
        return json.dumps(dict(history='keepLast',depth=1,reliability=reliability,durability=durability,
                              deadline=0.,lifespan=0.,liveliness='systemDefault',leaseDuration=0.))
    def mechanical_signature(stage):
        # 只排除ROS图、语义元数据；必须证明未借性能优化改变物理和相机成像。
        h=hashlib.sha256();count=0
        for p in sorted(stage.TraverseAll(),key=lambda p:str(p.GetPath())):
            if '/ROS2' in str(p.GetPath()):continue
            if not (p.IsA(UsdGeom.Gprim) or p.HasAPI(UsdPhysics.RigidBodyAPI) or p.IsA(UsdPhysics.Joint) or p.IsA(UsdGeom.Camera)):continue
            h.update((str(p.GetPath())+p.GetTypeName()+repr(p.GetAppliedSchemas())).encode())
            for a in sorted(p.GetAttributes(),key=lambda a:a.GetName()):
                if a.GetName().startswith('routeManager:'):continue
                v=a.Get();arr=np.asarray(v);h.update((a.GetName()+str(a.GetTypeName())).encode());h.update(arr.tobytes() if arr.dtype.kind not in 'OUS' else repr(v).encode());count+=1
            for r in sorted(p.GetRelationships(),key=lambda r:r.GetName()):
                if r.GetName().startswith('routeManager:'):continue
                h.update((r.GetName()+repr(r.GetTargets())).encode())
        return {'sha256':h.hexdigest(),'attributes':count}
    for name in ['humanoid_robot.usd','humanoid_dual_arms.usd']:
        f=args.output/name;omni.usd.get_context().open_stage(str(f.resolve()))
        for _ in range(4):omni.kit.app.get_app().update()
        s=omni.usd.get_context().get_stage();s.SetEditTarget(s.GetRootLayer())
        root=next(p for p in s.Traverse() if p.HasAttribute('routeManager:ros2Namespace'));rp=str(root.GetPath());gp=rp+'/ROS2/Graph';before=mechanical_signature(s)
        # 单机CPU与GPU副本对照表明GPU物理唤醒/同步开销显著；不改Hz、模型或驱动调参。
        scenes=[p for p in s.Traverse() if p.IsA(UsdPhysics.Scene)]
        if not scenes:
            scene=UsdPhysics.Scene.Define(s,rp+'/physics_scene')
            from pxr import Gf
            scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1))
            scene.CreateGravityMagnitudeAttr(9.81)
            api=PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
            api.CreateTimeStepsPerSecondAttr(240);api.CreateSolverTypeAttr('TGS')
            api.CreateEnableCCDAttr(True);api.CreateEnableStabilizationAttr(True)
            scenes=[scene.GetPrim()]
        for scene in scenes:
            api=PhysxSchema.PhysxSceneAPI.Apply(scene)
            api.CreateEnableGPUDynamicsAttr(False)
            api.CreateBroadphaseTypeAttr('MBP')
        nodes=list(s.GetPrimAtPath(gp).GetChildren());removed=[]
        for p in nodes:
            n=p.GetName()
            if n.startswith('Legacy') or n in ['Command_left_gripper','Command_right_gripper','Drive_left_gripper','Drive_right_gripper']:
                removed.append(n);s.RemovePrim(p.GetPath())
        def setval(node,field,value):
            attr=s.GetPrimAtPath(gp+'/'+node).GetAttribute('inputs:'+field)
            if not attr:raise ValueError((node,field))
            attr.Set(value)
        for side in ['left','right']:
            s.RemovePrim(gp+'/OpeningFeedback_'+side)
            # 原关节角仅作明确的内部诊断，禁止额外暴露直接夹爪控制入口。
            setval('Feedback_'+side+'_gripper','topicName',side+'_arm/internal/gripper_actuator/joint_states')
        for p in list(s.GetPrimAtPath(gp).GetChildren()):
            if p.GetName().startswith(('Opening','MeasuredAngle')):
                removed.append(p.GetName());s.RemovePrim(p.GetPath())
        if s.GetPrimAtPath(gp+'/VelocityCommand'):
            setval('VelocityCommand','nodeNamespace',ns);setval('VelocityCommand','topicName',contract.relative(contract.base('cmd_vel')))
            setval('OdometryPublisher','nodeNamespace',ns);setval('OdometryPublisher','topicName',contract.relative(contract.base('odom')))
            setval('DriveStatus','nodeNamespace',ns);setval('DriveStatus','topicName','chassis/internal/drive_phase')
            art=next(p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
            node=og.Controller.node(gp+'/DriveController')
            typ=og.Controller.attribute(gp+'/DriveController.inputs:configJson').get_resolved_type()
            og.Controller.create_attribute(node,'inputs:articulationPath',typ,og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT)
            for port in ['targetWrites','targetWakes']:
                og.Controller.create_attribute(node,'outputs:'+port,og.Type(og.BaseDataType.UINT),og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT)
            setval('DriveController','articulationPath',str(art.GetPath()))
            source=(scriptdir/'h012_swerve_embedded.py').read_text()+'\n'+(scriptdir/'h012_base_tensor_writer.py').read_text()
            setval('DriveController','script',source)
            for n in ['SteeringDrive','RollingDrive']:
                s.RemovePrim(gp+'/'+n);removed.append(n)
        camera_rows=[]
        for p in list(Usd.PrimRange(root)):
            if not p.IsA(UsdGeom.Camera):continue
            role=str(p.GetAttribute('routeManager:role').Get());modern=p.GetName()
            setval('Enable_' + role, 'value', role in DEFAULT_CAMERA_ROLES)
            for prefix,suffix in [('Image_','color/image_raw'),('Info_','color/camera_info')]:
                setval(prefix+role,'topicName',contract.relative(contract.camera(role,suffix.rsplit('/',1)[-1])))
            camera_rows.append({'prim':str(p.GetPath()),'model_name':modern,'role':role,
                'image_topic':ns+'/'+role+'/color/image_raw','info_topic':ns+'/'+role+'/color/camera_info'})
            if role in DEPTH_CAMERA_ROLES:
                topic = add_aligned_depth(s.GetRootLayer(), gp, role)
                camera_rows[-1]['depth_topic'] = ns + '/' + topic
        # TF按role隔离，保留已有link/optical frame名称，消费者显式remap tf与tf_static。
        for p in s.GetPrimAtPath(gp).GetChildren():
            typ=str(p.GetAttribute('node:type').Get() or '')
            if 'ROS2' not in typ:continue
            t=p.GetAttribute('inputs:topicName');topic=str(t.Get() or '') if t else ''
            if topic in ['tf','tf_static']:p.GetAttribute('inputs:nodeNamespace').Set(ns)
            q=p.GetAttribute('inputs:qosProfile')
            if q and topic not in ['tf','tf_static']:
                q.Set(qos('reliable' if 'Subscribe' in typ else 'bestEffort'))
            queue=p.GetAttribute('inputs:queueSize')
            if queue and topic not in ['tf','tf_static']:queue.Set(1)
        setval('JointStates','topicName','internal/joint_states')
        # 位姿桥只发布实际物理反馈；Runtime/Action仍由外部唯一管理器负责。
        og.Controller.edit(gp,{og.Controller.Keys.CREATE_NODES:[('PoseFeedback','omni.graph.scriptnode.ScriptNode')]})
        pn=og.Controller.node(gp+'/PoseFeedback');string=og.Controller.attribute(gp+'/Info_right_hand_camera.inputs:topicName').get_resolved_type()
        for n,t in [('inputs:articulationPath',string),('inputs:identity',string),('inputs:topicsJson',string),('inputs:time',og.Type(og.BaseDataType.DOUBLE))]:
            og.Controller.create_attribute(pn,n,t,og.AttributePortType.ATTRIBUTE_PORT_TYPE_INPUT)
        art=next(p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
        for key,v in [('articulationPath',str(art.GetPath())),('identity','dual' if 'dual' in name else 'full'),('script',(scriptdir/'h012_pose_feedback_embedded.py').read_text())]:setval('PoseFeedback',key,v)
        topics={side:{leaf:contract.arm(side,leaf) for leaf in ['flange_pose','tcp_pose','gripper_joint_state']} for side in ['left','right']}
        setval('PoseFeedback','topicsJson',json.dumps(topics))
        og.Controller.connect(og.Controller.attribute(gp+'/State.outputs:execOut'),og.Controller.attribute(gp+'/PoseFeedback.inputs:execIn'),update_usd=True)
        og.Controller.connect(og.Controller.attribute(gp+'/Time.outputs:simulationTime'),og.Controller.attribute(gp+'/PoseFeedback.inputs:time'),update_usd=True)
        # 删除旧节点后清理悬空数据连接，不保留看似存在但不可执行的接口。
        for p in s.Traverse():
            for a in p.GetAttributes():
                cs=a.GetConnections()
                if cs:a.SetConnections([x for x in cs if s.GetAttributeAtPath(x)])
        root.CreateAttribute('routeManager:ros2ContractVersion',Sdf.ValueTypeNames.String,custom=True).Set('ROS2 messages v2 / device bridge / 2026-11-17')
        root.CreateAttribute('routeManager:physicsExecution',Sdf.ValueTypeNames.String,custom=True).Set('PhysX CPU / 240Hz / RTX rendering on GPU; single robot measured configuration')
        root.GetAttribute('routeManager:legacyCompatibility').Set('Legacy direct control disabled; use canonical sim device endpoints and external Runtime arbiter')
        root.CreateAttribute('routeManager:tfIsolation',Sdf.ValueTypeNames.String,custom=True).Set(ns+'/tf and '+ns+'/tf_static; frame names match USD links')
        root.CreateAttribute('routeManager:scriptedFeedbackTopics',Sdf.ValueTypeNames.TokenArray,custom=True).Set(
            [ns+'/'+side+'_arm/feedback/'+leaf for side in ['left','right']
             for leaf in ['flange_pose','tcp_pose','gripper_joint_state']])
        after=mechanical_signature(s);assert before==after,('mechanics or optics changed',name,before,after)
        s.GetRootLayer().Save();reports[name]={'status':'built','sha256':sha(f),'mechanics_before':before,'mechanics_after':after,'removed_nodes':removed,'camera_mapping':camera_rows,'namespace':ns}
        print('V2_DEVICE_BRIDGE_BUILT',name,len(removed),flush=True)
    # 显式指定相机时沿用调用方的选择，省略时读取 USD 开关，日志使用实际启用的角色。
    run = args.output / 'run.sh'
    text = run.read_text().replace("if a.model=='full':extra+=", "extra+=")
    text = text.replace('按实际相机名启用RGB，可重复；默认全部关闭',
                        '指定本次启用的相机，可重复；省略时使用 USD 默认开关')
    start = text.index('    requested')
    end = text.index('    if requested-found:', start)
    camera_selection = """    requested = set(a.camera)
    found = set()
    available = []
    enabled_roles = []
    for q in Usd.PrimRange(robot):
        if not q.IsA(UsdGeom.Camera):
            continue
        available.append(q.GetName())
        role=q.GetAttribute('routeManager:role').Get()
        selectors = {q.GetName(), role}
        legacy = q.GetAttribute('routeManager:legacyCameraName')
        if legacy and legacy.Get():
            selectors.add(legacy.Get())
        switch = og.Controller.attribute(str(robot.GetPath()) + '/ROS2/Graph/Enable_' + role + '.inputs:value')
        if requested:
            matches = requested.intersection(selectors)
            og.Controller.set(switch, bool(matches))
            found.update(matches)
        if og.Controller.get(switch):
            enabled_roles.append(role)
"""
    text = text[:start] + camera_selection + text[end:]
    text = text.replace("','.join(found) or '关闭'", "','.join(enabled_roles) or '关闭'")
    run.write_text(text)
    (args.output.parent/'work/v2_build_report.json').write_text(json.dumps(reports,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
