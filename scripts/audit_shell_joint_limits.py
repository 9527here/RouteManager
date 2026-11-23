"""核对当前角度/行程范围；只以RM65官方值修正双臂，其余来源单列。"""
import json
import math
from pathlib import Path


ARM_LIMITS_DEG = [178.,130.,135.,178.,128.,360.]
OFFICIAL_URL = 'https://develop.realman-robotics.com/robot/robotParameter/RM65OntologyParameters/'


def apply_torso_no_backward(stage, root='/World/H012Preview'):
    from pxr import Usd,UsdPhysics,Sdf,Gf
    import numpy as np
    prim=next(p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.GetName()=='torso_pitch_joint')
    joint=UsdPhysics.RevoluteJoint(prim)
    q=joint.GetLocalRot0Attr().Get()
    R=np.asarray(Gf.Matrix3d(Gf.Quatd(q.GetReal(),Gf.Vec3d(q.GetImaginary())))).T
    assert joint.GetAxisAttr().Get()=='Y' and np.allclose(R@np.array([0,1,0]),[0,-1,0],atol=1e-9)
    old=[float(joint.GetLowerLimitAttr().Get()),float(joint.GetUpperLimitAttr().Get())]
    joint.GetUpperLimitAttr().Set(0.)
    prim.CreateAttribute('routeManager:positionLimitSource',Sdf.ValueTypeNames.String,custom=True).Set('用户2026-11-13要求躯干不能后仰；本轴正向为后仰，upperLimit=0；负向前倾沿用CAD下限待实机核定')
    return {'joint':'torso_pitch_joint','before_degrees':old,'after_degrees':[old[0],0.],
            'positive_direction':'后仰','negative_direction':'前倾','source':'用户明确禁止躯干后仰；负向前倾下限仍保留源CAD，非全范围避碰验收'}


def apply_arm_limits(stage, root='/World/H012Preview'):
    from pxr import Usd,UsdPhysics,Sdf
    changes=[]
    for side in ('left','right'):
        for axis,limit in enumerate(ARM_LIMITS_DEG,1):
            name=f'{side}_arm_{axis}_joint'
            prim=next(p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.GetName()==name and p.IsA(UsdPhysics.RevoluteJoint))
            j=UsdPhysics.RevoluteJoint(prim)
            old=[float(j.GetLowerLimitAttr().Get()),float(j.GetUpperLimitAttr().Get())]
            j.GetLowerLimitAttr().Set(-limit);j.GetUpperLimitAttr().Set(limit)
            prim.CreateAttribute('routeManager:positionLimitSource',Sdf.ValueTypeNames.String,custom=True).Set(OFFICIAL_URL)
            changes.append({'joint':name,'before_degrees':old,'after_degrees':[-limit,limit],'source':'RM65官方角度范围'})
    return changes


def describe(snapshot):
    rows=[]
    for joint in snapshot['joints']:
        row=dict(joint);name=row['name'];mimic=row['mimic']
        if name.startswith(('left_arm_','right_arm_')):
            axis=int(name.rsplit('_',2)[1]);limit=ARM_LIMITS_DEG[axis-1]
            row.update(export_lower=-limit,export_upper=limit,verification='官方角度范围已核对并修正',limit_source=OFFICIAL_URL)
        elif name=='torso_pitch_joint':
            row.update(export_lower=row['usd_lower'],export_upper=0.,verification='正向后仰禁止；前倾下限保留源CAD，未按真机核定',limit_source='用户2026-11-13明确要求；已核对实际轴向')
        elif '_gripper' in name:
            if mimic:
                ends=[mimic['offset'],.7*mimic['multiplier']+mimic['offset']]
            else:ends=[0.,.7]
            expected=sorted(math.degrees(v) for v in ends)
            assert abs(row['usd_lower']-expected[0])<.00002 and abs(row['usd_upper']-expected[1])<.00002,name
            row.update(export_lower=row['usd_lower'],export_upper=row['usd_upper'],verification='已核对0~0.7rad主动范围与原生联动倍率一致',limit_source='当前CTAG2F120仿真有效范围/原生Mimic；不是全机构硬件限位测量')
        else:
            row.update(export_lower=row['usd_lower'],export_upper=row['usd_upper'],verification='保留源CAD值，尚未取得真机限位确认',limit_source='URDF20261112原始URDF')
        q=math.degrees(row['current']) if row['kind']=='revolute' else row['current']
        assert row['export_lower']-1e-4<=q<=row['export_upper']+1e-4,name
        rows.append(row)
    return {'scope':'位置角度/行程限位核对，不将角度限位内等同于全范围无碰撞或真机验收',
            'arm_limits_degrees':ARM_LIMITS_DEG,'official_source':OFFICIAL_URL,'joints':rows}


def apply_live(executor, directory):
    import numpy as np
    import omni.usd
    from isaacsim.core.simulation_manager import SimulationManager
    out=Path(directory);snapshot=json.loads((out/'live_snapshot.json').read_text())
    report=describe(snapshot)
    assert not executor.world.is_playing()
    stage=omni.usd.get_context().get_stage();stage.SetEditTarget(stage.GetSessionLayer())
    q0=np.asarray(executor.articulation.get_joint_positions()).reshape(-1).copy()
    changes=apply_arm_limits(stage)
    changes.append(apply_torso_no_backward(stage))
    limits=np.asarray(executor.articulation._physics_view.get_dof_limits()).copy()
    names=list(executor.articulation.dof_names)
    for side in ('left','right'):
        for axis,limit in enumerate(ARM_LIMITS_DEG,1):
            limits[0,names.index(f'{side}_arm_{axis}_joint')]=np.deg2rad([-limit,limit])
    limits[0,names.index('torso_pitch_joint'),1]=0.
    executor.articulation._physics_view.set_dof_limits(limits,np.array([0],dtype=np.uint32))
    actual=np.asarray(executor.articulation._physics_view.get_dof_limits())
    assert np.allclose(actual,limits,atol=1e-6)
    assert np.array_equal(np.asarray(executor.articulation.get_joint_positions()).reshape(-1),q0)
    assert SimulationManager.get_physics_sim_view().is_valid and executor.articulation._physics_view.check()
    report['changes']=changes;report['runtime_and_usd_synced']=True
    (out/'joint_limit_audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    executor._shell_verified_arm_limits=True
    return report
