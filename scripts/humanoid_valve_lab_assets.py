"""从已验固定台架提取机器人/阀门1；只写新的输出副本。"""
import hashlib
import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
REFERENCE = REPO/'outputs/unified_workcell_20261103/valve_1/20261106_173500'


def build(output):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    source = REPO/'outputs/unified_workcell_20261103/bench.usdc'
    snapshot = json.loads((REFERENCE/'snapshot.json').read_text())
    plan = json.loads((REFERENCE/'plan.json').read_text())
    parameters_path=REPO/'assets/humanoid_valve_lab/runtime_parameters.json'
    parameters=json.loads(parameters_path.read_text())
    urdf=Path(plan['urdf'])
    if hashlib.sha256(urdf.read_bytes()).hexdigest()!=parameters['urdf_sha256']:
        raise RuntimeError('URDF已变化，需重新验证机器人与阀门基线')
    directory = Path(output)
    directory.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.Open(Usd.Stage.Open(str(source)).Flatten())
    UsdGeom.Xform.Define(stage, '/Workcell')
    editor = Usd.NamespaceEditor(stage)
    for old, new in [('/humanoid','/Workcell/Robot'),
                     ('/World/ValveStation','/Workcell/ValveStation'),
                     ('/World/PhysicsMaterials','/Workcell/PhysicsMaterials'),
                     ('/World/Physics_Materials','/Workcell/Physics_Materials')]:
        if stage.GetPrimAtPath(old):
            if not editor.MovePrimAtPath(old,new) or not editor.ApplyEdits():
                raise RuntimeError('USD重定位失败：'+old)
    for prim in list(stage.GetPseudoRoot().GetChildren()):
        if str(prim.GetPath())!='/Workcell':stage.RemovePrim(prim.GetPath())
    stage.SetDefaultPrim(stage.GetPrimAtPath('/Workcell'))
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.SetStageUpAxis(stage,'Z')
    root = stage.GetPrimAtPath('/Workcell/Robot/BenchWorldFixedJoint')
    joint = UsdPhysics.FixedJoint(root)
    pose = snapshot['base_pose']
    joint.GetLocalPos0Attr().Set(Gf.Vec3f(*pose['position']))
    q = pose['orientation']
    joint.GetLocalRot0Attr().Set(Gf.Quatf(q[0],Gf.Vec3f(*q[1:])))
    mount = stage.GetPrimAtPath('/Workcell/ValveStation/Mount')
    original = UsdGeom.XformCache().GetLocalToWorldTransform(mount).ExtractTranslation()
    target = snapshot['fixed_anchor']['pose']['position']
    delta = Gf.Vec3d(*target)-original
    UsdGeom.Xformable(stage.GetPrimAtPath('/Workcell/ValveStation')).AddTranslateOp(opSuffix='validated').Set(delta)
    for prim in list(stage.Traverse()):
        if prim.IsA(UsdGeom.Camera):stage.RemovePrim(prim.GetPath());continue
        if prim.GetName() in ('right_gripper_left_pad_link','right_gripper_right_pad_link','wheel_link'):
            prim.AddAppliedSchema('PhysxContactReportAPI')
            prim.CreateAttribute('physxContactReport:threshold',Sdf.ValueTypeNames.Float).Set(0.)
    path = directory/'workcell.usdc'
    stage.GetRootLayer().Export(str(path))
    metadata = {'schema':'humanoid_valve_lab_asset_v1', 'source':str(source),
        'source_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
        'reference':str(REFERENCE), 'reference_snapshot_sha256':hashlib.sha256((REFERENCE/'snapshot.json').read_bytes()).hexdigest(),
        'asset':str(path.resolve()), 'asset_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
        'runtime_parameters_sha256':hashlib.sha256(parameters_path.read_bytes()).hexdigest(),
        'urdf_sha256':parameters['urdf_sha256'],
        'robot_relative_path':'Robot','valve_relative_path':'ValveStation/Valve',
        'reference_policy':'same verified valve_runtime gates', 'snapshot':snapshot,
        'roll_deg':plan['roll_deg'], 'angle_deg':90.,
        'rigid_poses':json.loads((REFERENCE/'geometry/snapshot.json').read_text())['poses']}
    (directory/'asset.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2))
    return metadata


if __name__=='__main__':
    import argparse,sys
    sys.path.insert(0,str(REPO))
    parser=argparse.ArgumentParser();parser.add_argument('output',type=Path)
    parser.add_argument('--num-envs',type=int,default=4);parser.add_argument('--seed',type=int,default=20261110)
    parser.add_argument('--randomize-visuals',action='store_true');args=parser.parse_args()
    data=build(args.output)
    if args.randomize_visuals:
        from humanoid_valve_lab_visuals import prepare
        data['visuals']=prepare(data['asset'],args.output/'visuals',args.seed,args.num_envs)
        (args.output/'asset.json').write_text(json.dumps(data,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in data.items() if k not in ('snapshot','rigid_poses','visuals')},indent=2))
