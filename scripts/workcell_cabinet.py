"""将历史动力柜真实接触流程接入统一工作站；场景重置和实际机械动作分开记录。"""
import json
from pathlib import Path

REPO=Path(__file__).resolve().parents[1]

def _build_legacy_scene(output):
    from pxr import Usd,UsdPhysics,Gf
    out=Path(output)
    target=out/'cabinet_fixed_reported_handle.usdc'
    if target.exists():return target
    source=out/'mobile.usdc'
    wrapper=REPO/'outputs/cabinet_humanoid/cabinet_repaired.usda'
    if not source.exists() or not wrapper.exists():raise FileNotFoundError('缺少已有行走场景或动力柜验证模型')
    stage=Usd.Stage.Open(str(source));stage.Flatten().Export(str(target));stage=Usd.Stage.Open(str(target))
    for path in ['/World/PatrolCabinet','/World/L3Station','/World/OperationPanel',
                 '/World/ValveStation','/World/ValveStation2','/World/ValveStation3']:
        if stage.GetPrimAtPath(path):stage.RemovePrim(path)
    prim=stage.DefinePrim('/World/Cabinet','Xform');prim.GetReferences().AddReference(str(wrapper))
    shell=stage.GetPrimAtPath('/World/Cabinet/CabinetBody/CabinetBody')
    if not shell:raise RuntimeError('原动力柜壳路径已改变')
    UsdPhysics.CollisionAPI.Apply(shell).CreateCollisionEnabledAttr(True)
    UsdPhysics.MeshCollisionAPI.Apply(shell).CreateApproximationAttr('none')
    # 历史轨迹依赖稳定基座；统一入口明确使用物理固定台架，不伪装自由底盘驻车。
    for body in Usd.PrimRange(stage.GetPrimAtPath('/humanoid')):
        if body.HasAPI(UsdPhysics.ArticulationRootAPI):body.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    anchor=UsdPhysics.FixedJoint(stage.GetPrimAtPath('/humanoid/BenchWorldFixedJoint'))
    if not anchor:raise RuntimeError('缺少已验台架固定关节')
    anchor.CreateJointEnabledAttr(True)
    anchor.CreateLocalPos0Attr(Gf.Vec3f(.12053103,-.00074378,.32948))
    anchor.CreateLocalPos1Attr(Gf.Vec3f(0))
    anchor.CreateLocalRot0Attr(Gf.Quatf(1.))
    anchor.CreateLocalRot1Attr(Gf.Quatf(1.))
    UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
    from pxr import PhysxSchema
    for prim in stage.Traverse():
        if prim.GetName()in ('right_gripper_left_pad_link','right_gripper_right_pad_link'):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
    from l3_grasp_geometry import install_selector_collision
    install_selector_collision(stage,'/World/Cabinet',body_path='/World/Cabinet/Knob01_Base/Knob01',mesh_path='/World/Cabinet/Knob01_Base/Knob01/Knob01')
    stage.GetRootLayer().Save()
    return target


def build_scene(output):
    """在已验台架上增加独立的把手中心碰撞层，原台架和来源资产不改写。"""
    from pxr import Usd
    out=Path(output);base=_build_legacy_scene(out)
    target=out/'cabinet_fixed_center_handle.usda'
    body_path='/World/Cabinet/Knob01_Base/Knob01'
    if target.exists():
        stage=Usd.Stage.Open(str(target));body=stage.GetPrimAtPath(body_path) if stage else None
        if not body or body.GetCustomDataByKey('robot_grasp_collision_revision')!='axial_center_handle_v1':
            raise RuntimeError('现有中心把手场景版本不匹配，请检查已有文件')
        return target
    stage=Usd.Stage.CreateInMemory()
    stage.GetRootLayer().subLayerPaths=[str(base.resolve())]
    from l3_grasp_geometry import install_center_handle_collision
    report=install_center_handle_collision(stage,body_path=body_path,mesh_path=body_path+'/Knob01')
    if not stage.GetRootLayer().Export(str(target)):
        raise RuntimeError('中心把手碰撞层保存失败')
    (out/'cabinet_center_collision_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    return target

def attach_probe(executor, output):
    from cabinet_inspect import CabinetProbe
    from pxr import Usd,UsdPhysics
    probe=CabinetProbe(executor,output);probe.output.mkdir(parents=True,exist_ok=True)
    for prim in Usd.PrimRange(probe.stage.GetPrimAtPath('/World/Cabinet')):
        if not prim.IsA(UsdPhysics.Joint):continue
        joint=UsdPhysics.Joint(prim);b0=joint.GetBody0Rel().GetTargets();b1=joint.GetBody1Rel().GetTargets()
        if not b0 or not b1:continue
        name=prim.GetName().removesuffix('_Joint')
        probe.controls[name]={'joint':str(prim.GetPath()),'kind':'linear' if prim.IsA(UsdPhysics.PrismaticJoint) else 'angular',
          'body0':str(b0[0]),'body1':str(b1[0]),'lower':prim.GetAttribute('physics:lowerLimit').Get(),
          'upper':prim.GetAttribute('physics:upperLimit').Get()}
    if not {'Btn05','Knob01'}<=probe.controls.keys():raise RuntimeError('动力柜缺少已验按钮或旋钮关节')
    executor._cabinet_probe=probe
    return probe


def _try_hold(contact):
    """失效的Tensor视图不能再读写；保持失败也不能覆盖原始异常。"""
    fault=getattr(getattr(contact,'executor',None),'_physics_view_fault',None)
    if fault:return {'attempted':False,'error':str(fault)}
    try:
        contact._hold_arm()
        return {'attempted':True,'error':None}
    except Exception as error:
        return {'attempted':True,'error':str(error)}


def _hold_cancelled_knob(contact, attrs, original, open_fraction, pre, result):
    if not (contact._robot_cancel or contact._motion_failed):return False
    # 停止时保留已释放的轴驱动，不能在仍夹持时突然恢复大位置伺服。
    hold=_try_hold(contact)
    contact.pending_recovery={'attrs':attrs,'original':dict(original),'grip_fraction':open_fraction,'pre':pre}
    result.update(cancelled=contact._robot_cancel,**{'pass':False},recovery_required=True,hold=hold)
    return True


def run(executor, output, action):
    import numpy as np
    from cabinet_contact import CabinetContact
    from l3_robot_contact import L3RobotContact
    directory=Path(output);directory.mkdir(parents=True,exist_ok=True)
    stop=directory/'STOP'
    if action not in ('cabinet_button','cabinet_knob'):raise ValueError('未接入的人形动力柜动作')
    if getattr(executor,'_workcell_mode',None)!='cabinet':raise RuntimeError('当前不是动力柜验证场景')
    if not executor.articulation._physics_view.shared_metatype.fixed_base:
        raise RuntimeError('动力柜接触需固定台架，当前未固定')
    class Contact(L3RobotContact):
        def __init__(self):
            CabinetContact.__init__(self,executor)
            self.station=self;self.output=directory;self.probe.output=directory
            self._robot_cancel=False;self._motion_failed=False;self._status='开始动力柜动作'
            self.motion_paths=[];self.motion_timing=[]
            if action=='cabinet_knob':
                from valve_feedback import capture
                snapshot=capture(executor,'/World/Cabinet/Knob01_Base')
                self.pad_sources=snapshot['state']['sides']['right']['pad_support_sources']
                self.knob_axis_point=np.asarray(snapshot['wheel_joint']['axis_point_world'],dtype=float)
                self.knob_axis=np.asarray(snapshot['wheel_joint']['axis_world'],dtype=float)
                contacts=snapshot['contacts']
                self.knob_report_configuration={'wheel_report_api':contacts['wheel_report_api'],
                    'pad_report_apis':contacts['pad_report_apis']}
                self.knob_trace=[]
        def _state(self):
            state=CabinetContact._state(self)
            if hasattr(self,'pad_sources'):
                from l3_manipulation import L3Manipulation
                point,*_=L3Manipulation.pad_measure(self)
                state['sides']['right']['tcp']['position']=point.tolist()
            return state
        def _verify_knob_grasp(self,info,label='center_handle'):
            from l3_contact_grasp import close_loaded
            from valve_feedback import _mesh_vertices_in_body
            body=self.probe.stage.GetPrimAtPath(info['body1'])
            part=self.probe.stage.GetPrimAtPath(info['body1']+'/GripCollisionCenterHandle')
            if not part:raise RuntimeError('缺少中心把手碰撞体，请重新进入动力柜验证场景')
            try:close_loaded(self,info['body1'],_mesh_vertices_in_body(part,body),label)
            except Exception:
                self._motion_failed=True
                raise
        def plan_button(self,name='Btn05',approach_gap=.060):
            return CabinetContact.plan_button(self,name,approach_gap)
        def stop(self):
            self._robot_cancel=True;_try_hold(self)
        def _contact_step(self):
            if stop.exists():
                self._robot_cancel=True;_try_hold(self);raise InterruptedError('用户停止动力柜动作')
            executor.step(render=True)
        def _move_arm(self,target,frames=180,settle=120):
            try:
                # 旧旋钮连续小段settle=0表示不额外等待，不是要求零采样证明停稳。
                return super()._move_arm(target,frames=frames,settle=settle) if settle else self._stream_segment(target)
            except Exception:
                self._motion_failed=True;_try_hold(self);raise
        def _stream_segment(self,target):
            start,_=self._arm_feedback();goal=np.asarray(target,dtype=float)
            count=self._segment_frames(start,goal,float(executor.world.get_rendering_dt()))
            self._follow_arm_segment(start,goal,count)
            actual,_=self._arm_feedback()
            return float(np.max(abs(actual-goal)))
        def _follow_knob_arc(self,waypoints,initial_rotation,body_path):
            from knob_motion import follow_arc
            try:
                return follow_arc(self,waypoints,initial_rotation,body_path,self.knob_report_configuration)
            except Exception:
                self._motion_failed=True;_try_hold(self);raise
        def _finish_knob(self,attrs,original,grip_fraction,pre,result):
            if stop.exists():self._robot_cancel=True
            if _hold_cancelled_knob(self,attrs,original,grip_fraction,pre,result):return
            CabinetContact._finish_knob(self,attrs,original,grip_fraction,pre,result)
    contact=Contact();executor._workcell_cabinet_contact=contact
    # 已验工位参考初态，离开后不能假称仍有资格直接操作。
    pose=executor._swerve_base_pose()
    if np.linalg.norm(pose[:2]-[.12053103,-.00074378])>.05 or abs(pose[2])>np.radians(3.):
        raise RuntimeError('已离开动力柜验证站位，请先重置进入动力柜场景')
    saved,_=contact._arm_feedback();contact.saved_q=saved.copy()
    try:
        result=CabinetContact.run_button(contact,'Btn05') if action=='cabinet_button' else CabinetContact.run_knob(contact,'Knob01')
        if not result.get('pass'):raise RuntimeError('动力柜接触反馈未达标')
        contact._move_arm(saved,settle=180)
        result.update(action_id=action,execution_mode='robot_contact',motion_timing=contact.motion_timing)
        (directory/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,default=str))
        return result
    except Exception as error:
        hold=_try_hold(contact)
        # 动作中断时保留当前夹持/驱动状态，并暂停，避免退出后无监控物理步继续运动。
        try:executor.world.pause()
        except Exception:pass
        (directory/'failure.json').write_text(json.dumps({'error':str(error),'cancelled':contact._robot_cancel,
           'recovery_required':hasattr(contact,'pending_recovery'),'hold':hold},ensure_ascii=False,indent=2))
        raise
    finally:
        if not getattr(executor,'_physics_view_fault',None):
            try:contact._set_arm_velocity(np.zeros(6))
            except Exception:pass
        contact.subscription=None

def recover(executor):
    contact=getattr(executor,'_workcell_cabinet_contact',None)
    pending=getattr(contact,'pending_recovery',None)
    if not pending:raise RuntimeError('没有待恢复的动力柜夹持动作')
    (contact.output/'STOP').unlink(missing_ok=True)
    contact._robot_cancel=False;contact._motion_failed=False
    executor.world.play()
    executor.set_gripper_position(side='right',fraction=pending['grip_fraction'])
    for _ in range(120):contact._contact_step()
    for key,value in pending['original'].items():pending['attrs'][key].Set(value)
    contact._move_arm(pending['pre'],settle=180)
    contact._move_arm(contact.saved_q,settle=180)
    del contact.pending_recovery
    result={'success':True,'original_action_completed':False,'message':'动力柜松爪退出完成，原动作未自动重试'}
    (contact.output/'recovery.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    return result
