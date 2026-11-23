"""补齐新CAD零驱动，复用项目已有RM65仿真参考；必须在SimulationApp后调用。"""
import hashlib
import re
from pathlib import Path


def apply_reference(stage, reference):
    from pxr import Usd, UsdPhysics
    reference=Path(reference)
    ref=Usd.Stage.Open(str(reference))
    lookup={p.GetName():p for p in ref.Traverse() if p.IsA(UsdPhysics.Joint)}
    body_mapping={'tn__SJJOINT_qA':'lift_joint','tn__XBJOINT_qA':'torso_pitch_joint',
        'tn__TBJOINT_qA':'head_yaw_joint','tn__TBFYJOINT_pD':'head_pitch_joint',
        'tn__XBXJJOINT_pD':'right_camera_rojoint'}
    changes=[]
    for p in stage.Traverse():
        if not p.IsA(UsdPhysics.Joint):continue
        name=p.GetName();match=re.match(r'tn__([YZ])([1-6])JOINT_',name)
        mapped=(('right' if match[1]=='Y' else 'left')+'_arm_'+match[2]+'_joint') if match else body_mapping.get(name)
        if not mapped:continue
        source=lookup[mapped]
        kind='linear' if p.IsA(UsdPhysics.PrismaticJoint) else 'angular'
        before=UsdPhysics.DriveAPI(p,kind);other=UsdPhysics.DriveAPI(source,kind)
        original={'type':before.GetTypeAttr().Get(),'stiffness':before.GetStiffnessAttr().Get(),
                  'damping':before.GetDampingAttr().Get(),'max_force':before.GetMaxForceAttr().Get()}
        # 同为force驱动；仅补既有仿真增益，质量、限位及源力矩/力上限保持。
        assert original['type']==other.GetTypeAttr().Get()=='force'
        assert other.GetStiffnessAttr().Get()>0
        before.GetStiffnessAttr().Set(other.GetStiffnessAttr().Get())
        before.GetDampingAttr().Set(other.GetDampingAttr().Get())
        changes.append({'joint':name,'reference_joint':mapped,'before':original,
            'after':{'type':before.GetTypeAttr().Get(),'stiffness':before.GetStiffnessAttr().Get(),
                     'damping':before.GetDampingAttr().Get(),'max_force':before.GetMaxForceAttr().Get()}})
    return {'reference':str(reference),'reference_sha256':hashlib.sha256(reference.read_bytes()).hexdigest(),
        'policy':'仿真参考增益，非真机标定；保留源质量/惯量、限位、力矩/力上限、几何与安装方向',
        'changes':changes}
