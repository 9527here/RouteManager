"""D3 储能开关任务、交付版本检查、统一批次和正式轨迹提交入口。"""
import datetime as dt
import fcntl
import hashlib
import json
import os
import shutil
import tempfile
from pathlib import Path
import time
import uuid

import numpy as np

from .protocol import ARENA_REV,ROOT, SEEDS, digest, atomic_json
from .report import read_json, write_report
from .runner import cancellation, now

PROTOCOL = "routemanager.d3_knob/v1"
TASK = "d3_storage_knob_on"
INSTRUCTION = "用右手把 D3 测试柜的储能开关从关档拧到开档，松开并退出。"


def default_package():
    return Path(os.environ.get("ROUTEMANAGER_D3_PACKAGE", Path.home()/"data/第20版_20261120_D3清晰铭牌资产/D3测试柜_模型包"))


def receipt_ready(package, receipt, actual, op):
    if receipt.get("file_sha256") != actual:
        return False
    if "checks" in receipt:
        checks = receipt["checks"]
        return isinstance(checks, dict) and bool(checks) and all(v is True for v in checks.values())
    # 新交付用同版本的检查器实测记录代替布尔检查表。两种滑块均须把 026 转开再回零。
    if receipt.get("记录文件") != "检查器验收.json":
        return False
    try:
        report = read_json(package/"检查器验收.json")
        if report["cabinet_sha256"] != actual or report["inspector_rows"].get("Item026") is None:
            return False
        for mode in ("joint_state", "drive_target"):
            rows = report["sliders"][mode]["026"]
            if [r["state"] for r in rows] != [0, 1, 0]:
                return False
            if not all(abs(r["degrees"] - op["positions"][r["state"]]) < 1.7 for r in rows):
                return False
            off, on, reset = (r["levels"]["018"] for r in rows)
            if not (on - max(off, reset) >= 45 and abs(reset-off) <= 8):
                return False
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return False
    return True


def assets(package, robot=None):
    package = Path(package).expanduser().resolve(strict=True)
    catalog = read_json(package/"cabinet.json")
    expected = catalog["robot_sha256"]
    if robot is None:
        library = ROOT/"third_party/vla_assets/L2_仿真运行/机器人/H012_RM65"
        robot = next((p for p in sorted(library.rglob("humanoid_robot.usd")) if digest(p)==expected),None)
        if robot is None:
            raise ValueError("资产库中找不到 D3 清单登记的 H012 整机 USD")
    robot = Path(robot).expanduser().resolve(strict=True)
    if digest(robot)!=expected:
        raise ValueError("H012 整机与 D3 交付清单中的机器人哈希不一致")
    op, = [o for o in catalog["physics"]["operators"] if o["key"]=="Item026"]
    if op["kind"]!="selector" or op["states"]!=["关","开"] or op["positions"][0]!=0 or op["positions"][1]<=0:
        raise ValueError("当前清单中的 026 与关转开的任务定义不匹配")
    scene = package/"GGD_D3.usda"
    receipt = package/"验收记录.json"
    accepted = read_json(receipt) if receipt.is_file() else {}
    actual = digest(scene)
    return package,robot,dict(cabinet_sha256=actual,receipt_sha256=accepted.get("file_sha256"),
        package_ready=receipt_ready(package,accepted,actual,op),
        robot_sha256=expected,target_name=op["name"],target_deg=float(op["positions"][1]),operator=op["key"])


def asset_files(directory,paths):
    return {str(p.relative_to(directory)):digest(p) for p in sorted(paths) if p.is_file()}


def snapshot_sources(out,package,robot,m):
    root = out/"dataset/assets/workcell"
    for name,source in (("robot",robot.parent),("cabinet",package)):
        for rel,expected in m["assets"][name].items():
            dest = root/name/rel
            dest.parent.mkdir(parents=True,exist_ok=True)
            if not dest.exists():
                with tempfile.NamedTemporaryFile(dir=dest.parent,delete=False) as stream:
                    tmp = Path(stream.name)
                try:
                    shutil.copyfile(source/rel,tmp)
                    if digest(tmp)!=expected:
                        raise ValueError(f"冻结资产时文件发生变化：{source/rel}")
                    tmp.replace(dest)
                finally:
                    tmp.unlink(missing_ok=True)
            elif digest(dest)!=expected:
                raise ValueError(f"已冻结的资产摘要不符：{dest}")
    return root/"cabinet",root/"robot"/robot.name,root/"workcell.usda"


def setup(sub,positive,seed_value):
    sub.add_argument("--mode",choices=("inspect","eval","collect"),default="eval")
    sub.add_argument("--package",type=Path,default=default_package())
    sub.add_argument("--robot-usd",type=Path)
    sub.add_argument("--released-sha256",help="资产方明确交付的柜体 SHA-256")
    sub.add_argument("--wait-for-release",action="store_true",help="轻量等待此目录的交付验收通过，再执行本次采集")
    sub.add_argument("--seeds",type=seed_value,nargs="+")
    sub.add_argument("--repeats",type=positive,default=1)
    sub.add_argument("--horizon",type=positive,default=310)
    sub.add_argument("--policy",choices=("reference","hold","http","lerobot"),default="reference")
    sub.add_argument("--endpoint")
    sub.add_argument("--model-id")
    sub.add_argument("--checkpoint",type=Path)
    sub.add_argument("--model-device",default="cuda")
    sub.add_argument("--rgb",action="store_true")
    sub.add_argument("--output",type=Path)
    sub.add_argument("--resume",action="store_true")


def run(args):
    if args.wait_for_release:
        return wait_for_release(args)
    return run_ready(args)


def wait_for_release(args):
    if args.mode!="collect" or not args.output:
        raise ValueError("等待交付需要采集模式和独立输出目录")
    out = args.output.resolve()
    out.mkdir(parents=True,exist_ok=True)
    with (out/"wait.lock").open("a") as lock,cancellation() as flag:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if (out/"manifest.json").exists():
            if not args.resume:
                raise ValueError("已有批次，需要显式续跑")
        elif any(p.name not in {"wait.lock","web_request.json","launcher.log","status.json","STOP"}
                 and not p.match("stop_*.history") for p in out.iterdir()):
            raise ValueError("等待采集的输出目录已有其他文件")
        if args.resume and (out/"STOP").exists():
            (out/"STOP").rename(out/f"stop_{time.time_ns()}.history")
        last = None
        planned = len(args.seeds or [41001,41007])*args.repeats
        while not flag[0] and not (out/"STOP").exists():
            try:
                _,_,info = assets(args.package,args.robot_usd)
                if info["package_ready"] or args.released_sha256==info["cabinet_sha256"]:
                    break
                detail = "柜体 "+info["cabinet_sha256"]+"；验收 "+str(info["receipt_sha256"])
            except (OSError,KeyError,ValueError) as exc:
                detail = str(exc)
            if detail!=last:
                atomic_json(out/"status.json",dict(state="waiting_asset",pid=os.getpid(),scored=0,planned=planned,
                            updated=now(),detail=detail))
                last = detail
            for _ in range(30):
                if flag[0] or (out/"STOP").exists():
                    break
                time.sleep(1)
        if flag[0] or (out/"STOP").exists():
            atomic_json(out/"status.json",dict(state="interrupted",pid=os.getpid(),scored=0,planned=planned,updated=now()))
            return {"state":"interrupted","directory":str(out)}
        return run_ready(args)


def run_ready(args):
    package,robot,info = assets(args.package,args.robot_usd)
    if args.mode=="inspect":
        return dict(package=str(package),robot=str(robot),**info)
    if args.released_sha256 and args.released_sha256!=info["cabinet_sha256"]:
        raise ValueError("指定的交付版本与模型包不一致")
    collect = args.mode=="collect"
    if collect and not (info["package_ready"] or args.released_sha256==info["cabinet_sha256"]):
        raise ValueError("D3 柜体版本与交付验收记录不一致，等待资产方定版后才能采集")
    seeds = args.seeds or ([41001,41007] if collect else list(SEEDS))
    if len(set(seeds))!=len(seeds) or (collect and set(seeds).intersection(SEEDS)):
        raise ValueError("种子重复，或采集种子与保留的评测种子交叉")
    if args.policy=="http" and not (args.endpoint and args.model_id):
        raise ValueError("HTTP 策略需要服务地址和模型版本")
    if args.policy=="lerobot" and not args.checkpoint:
        raise ValueError("需要 H012 七维动作 checkpoint")
    if args.resume and not args.output:
        raise ValueError("续跑需要原批次目录")
    output = (args.output or ROOT/"outputs/power_eval"/dt.datetime.now().strftime("d3_%Y%m%d_%H%M%S_%f")).resolve()
    output.mkdir(parents=True,exist_ok=True)
    snapshots = asset_files(package,[package/n for n in ("GGD_D3.usda","cabinet.json","d3_controls.py","验收记录.json","检查器验收.json")]+
                            [p for folder in ("textures","mdl","optics") for p in (package/folder).rglob("*")])
    robot_files = asset_files(robot.parent,[robot,*((robot.parent/"components").rglob("*"))])
    code = Path(__file__).parent
    code_files = [*code.glob("d3*.py"),code/"kinematics.py",code/"policies.py",code/"wrist_preview.py"]
    code_files.extend((ROOT/"scripts").glob("human_episode_*.py"))
    identity = args.model_id if args.policy=="http" else args.policy
    if args.policy=="lerobot":
        files = asset_files(args.checkpoint,args.checkpoint.rglob("*"))
        if not any(f.endswith((".safetensors",".bin")) for f in files):
            raise ValueError("checkpoint 缺少权重")
        identity = "lerobot/"+hashlib.sha256(json.dumps(files,sort_keys=True).encode()).hexdigest()
    rgb = collect or args.rgb
    if args.checkpoint and args.policy=="lerobot":
        rgb |= any(k.startswith("observation.images.") for k in read_json(args.checkpoint/"config.json").get("input_features",{}))
    manifest = dict(protocol=PROTOCOL,arena_revision=ARENA_REV,task=TASK,embodiment="H012 驻车整机 / CTAG2F120",mode=args.mode,
        assets=dict(cabinet=snapshots,robot=robot_files),source=dict(package=str(package),robot=str(robot)),
        release=dict(receipt=info["receipt_sha256"],confirmed_sha256=args.released_sha256),seeds=seeds,repeats=args.repeats,
        planned=len(seeds)*args.repeats,policy=args.policy,policy_id=identity,training={},endpoint=args.endpoint,
        privileged_reference=args.policy=="reference",horizon=args.horizon,control_hz=30,physics_hz=240,rgb=bool(rgb),
        eval_background={"mode":"d3"},eval_initial="parked",action_mode="joint_gripper_width",disturbance="none",
        model_device=args.model_device if args.policy=="lerobot" else ("remote" if args.policy=="http" else "cpu"),
        runtime="Isaac Sim 6.2 CPU PhysX",thresholds=dict(angle_deg=3,clearance_m=.025,open_m=.03,hold_steps=12,
        consecutive_bilateral_physics_steps=3,minimum_loaded_fraction=.45),target_deg=info["target_deg"],
        code_sha256=hashlib.sha256(json.dumps(asset_files(ROOT,code_files),sort_keys=True).encode()).hexdigest())
    with (output/"run.lock").open("a") as lock,cancellation() as flag:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        path = output/"manifest.json"
        if path.exists():
            if not args.resume or read_json(path)!=manifest:
                raise ValueError("续跑批次的清单与本次配置不一致")
        else:
            allowed = {"web_request.json","run.lock","launcher.log","STOP"}
            if args.wait_for_release:
                allowed.update(("wait.lock","status.json"))
            if any(p.name not in allowed and not (args.wait_for_release and p.match("stop_*.history")) for p in output.iterdir()):
                raise ValueError("输出目录已有数据")
            atomic_json(path,manifest)
        if args.resume and (output/"STOP").exists():
            (output/"STOP").rename(output/f"stop_{time.time_ns()}.history")
        (output/"episodes").mkdir(exist_ok=True)
        from .runner import evaluation_slot
        with evaluation_slot(lambda:flag[0] or (output/"STOP").exists()) as acquired:
            if not acquired:
                flag[0] = True
            return run_cases(args,output,manifest,robot,package,flag)


def run_cases(args,out,m,robot,package,flag):
    from .d3_record import EpisodeObserver
    from .d3_rollout import execute
    from .d3_world import KnobWorld
    from .env import boot
    from .policies import HTTPPolicy,LeRobotPolicy

    def stopped():
        return flag[0] or (out/"STOP").exists()

    if args.resume and args.mode=="collect":
        restore_committed(out)
    done = {p.stem for p in (out/"episodes").glob("*.json") if read_json(p)["status"]=="scored"}
    def status(state,**more):
        atomic_json(out/"status.json",dict(state=state,scored=len(done),planned=m["planned"],
                    pid=os.getpid(),updated=now(),**more))

    app = w = None
    failed = False
    try:
        status("preparing")
        if len(done)<m["planned"] and not stopped():
            if args.policy=="lerobot":
                from .integrations import prepare_lerobot
                prepare_lerobot()
            app = boot()
            stage_file = out/"workcell.usda"
            if args.mode=="collect":
                package,robot,stage_file = snapshot_sources(out,package,robot,m)
            w = KnobWorld(app,package,robot,stage_file,rgb=m["rgb"],portable=args.mode=="collect")
            w.archived_assets = []
            if args.mode=="collect":
                for p in sorted(stage_file.parent.rglob("*")):
                    if p.is_file() and "__pycache__" not in p.parts:
                        w.archived_assets.append(dict(uri=p.relative_to(out/"dataset").as_posix(),
                            sha256=digest(p),size_bytes=p.stat().st_size,
                            asset_type="d3_workcell_stage" if p==stage_file else "workcell_dependency"))
            atomic_json(out/"workcell.json",dict(robot_dofs=w.arm.max_dofs,cabinet_dofs=w.cabinet.view.max_dofs,
                target=w.op,grip_center_world_m=w.point.tolist(),axis_world=w.axis.tolist(),
                pregrasp_q_rad=w.pre.tolist(),joint_names=list(w.arm.shared_metatype.dof_names),
                camera_calibration=w.rig.calibration if w.rig else {},gripper=w.model))
            if args.mode=="collect":
                path = out/"preflight"
                path.mkdir(exist_ok=True)
                check = dict(seed=31001,horizon=310,instruction=INSTRUCTION,policy_seed=31001)
                for candidate,horizon in (("reference",310),("hold",45)):
                    obs = EpisodeObserver(w,check,path,{**m,"policy":candidate},preview=candidate=="reference")
                    evidence = execute(w,{**check,"horizon":horizon},candidate,stopped,obs)
                    obs.finish({**evidence,"status":"scored"})
                    atomic_json(path/(candidate+".json"),evidence)
                    if stopped():
                        status("interrupted")
                        return {"state":"interrupted","directory":str(out)}
                    bad_hold = evidence["success"] or abs(evidence["final_angle_deg"])>1 or evidence["lamp_final"]
                    if (candidate=="reference" and not evidence["success"]) or (candidate=="hold" and bad_hold):
                        raise RuntimeError("D3 采集前整机接触或静止对照未通过")
            policy = args.policy
            if policy=="http":
                policy = HTTPPolicy(args.endpoint,"joint_gripper_width",args.model_id)
            elif policy=="lerobot":
                policy = LeRobotPolicy(args.checkpoint,args.model_device,robot_type="h012_full")
            for seed in m["seeds"]:
                for repeat in range(1,m["repeats"]+1):
                    case = f"{TASK}-s{seed}-r{repeat}"
                    if stopped() or case in done:
                        continue
                    spec = dict(id=case,task=TASK,instruction=INSTRUCTION,language="canonical",seed=seed,repeat=repeat,
                                horizon=args.horizon,policy_seed=int(np.random.SeedSequence([seed,repeat]).generate_state(1)[0]))
                    status("running",current=spec)
                    row_path = out/"episodes"/(case+".json")
                    if row_path.exists():
                        archive = out/"attempts"
                        archive.mkdir(exist_ok=True)
                        row_path.rename(archive/f"{case}-{time.time_ns()}.json")
                    source_id = case+"-"+uuid.uuid4().hex[:10] if args.mode=="collect" else None
                    observer = EpisodeObserver(w,spec,out,m,source_id,preview=case==f"{TASK}-s{m['seeds'][0]}-r1")
                    row = dict(**spec,started=now(),reason="error",status="error",success=False,
                               policy_ms=[],observation_to_physics_ms=[],interventions=0)
                    try:
                        row.update(execute(w,spec,policy,stopped,observer))
                        row["status"] = "interrupted" if row["reason"]=="interrupted" else "scored"
                    except Exception as exc:
                        row["error"] = str(exc)
                        raise
                    finally:
                        row["ended"] = now()
                        try:
                            row["source_episode"] = observer.finish(row)
                        except Exception as exc:
                            row.update(status="error",reason="error",success=False,error="轨迹封存或验证失败："+str(exc))
                            raise
                        finally:
                            atomic_json(row_path,row)
                    if row["status"]=="scored":
                        done.add(case)
                    write_report(out,m)
        status("completed" if len(done)==m["planned"] else "interrupted")
        return {"directory":str(out),"scored":len(done),"planned":m["planned"]}
    except Exception as exc:
        failed = True
        status("error",error=str(exc))
        raise
    finally:
        try:
            write_report(out,m)
        finally:
            if w:
                w.close()
            if app:
                app.close(exit_code=int(failed))


def restore_committed(out):
    """清单先于评测 JSON 提交；两次写入间若被打断，从已封存证据恢复。"""
    from scripts.human_episode_store import committed,manifest,relative_file
    from scripts.human_episode_replay import validate
    from scripts.review_human_episode import build
    root = out/"dataset"
    if not (root/"manifests/episodes.jsonl").is_file():
        return
    restored = set()
    for ep,entry in manifest(root).items():
        path = relative_file(root,entry["path"])
        _,_,sources = committed(path)
        stored = next((item for item in sources if item.get("asset_type")=="evaluation"),None)
        if not stored:
            raise ValueError("已提交的 D3 轨迹缺少评分原件")
        row = read_json(relative_file(root,stored["uri"]))
        if row["status"]!="scored":
            continue
        case = row["id"]
        if case!=f"{TASK}-s{int(row['seed'])}-r{int(row['repeat'])}" or case in restored:
            raise ValueError("数据清单含重复或异常的 D3 回合标识")
        restored.add(case)
        dest = out/"episodes"/(case+".json")
        if dest.is_file():
            previous = read_json(dest)
            if previous.get("status")=="scored" and (previous.get("source_episode") or {}).get("episode_id")==ep:
                continue
        audit = validate(path)
        build(root,ep,out/"reviews"/(ep+".html"))
        row["source_episode"] = dict(episode_id=ep,path=entry["path"],quality=audit["quality_status"],
            aligned_frames=entry["aligned_frame_count"],training_frames=audit["training_frame_count"])
        atomic_json(dest,row)


def web_arguments(data):
    mode,policy = data.get("mode","eval"),data.get("policy","reference")
    if mode not in ("eval","collect") or policy not in ("reference","hold","http","lerobot"):
        raise ValueError("未知 D3 运行模式或策略")
    waiting = data.get("wait_release",False) is True and mode=="collect"
    if mode=="collect" and not waiting and not assets(default_package())[2]["package_ready"]:
        raise ValueError("当前 D3 柜体与交付验收记录不匹配")
    seeds = data.get("seeds")
    repeats,horizon = data.get("repeats",1),data.get("horizon",310)
    if type(repeats) is not int or repeats<1 or type(horizon) is not int or horizon<1:
        raise ValueError("重复次数与控制步预算必须为正整数")
    args = ["--mode",mode,"--policy",policy,"--repeats",str(repeats),"--horizon",str(horizon)]
    if waiting:
        args.append("--wait-for-release")
    if seeds:
        if not isinstance(seeds,list) or any(type(s) is not int or not 0<=s<2**32 for s in seeds) or len(set(seeds))!=len(seeds):
            raise ValueError("种子必须是不重复的非负整数")
        if mode=="collect" and set(seeds).intersection(SEEDS):
            raise ValueError("采集种子与保留评测种子交叉")
        args += ["--seeds",*map(str,seeds)]
    if data.get("rgb"):
        args.append("--rgb")
    required = ("endpoint","model-id") if policy=="http" else ("checkpoint",) if policy=="lerobot" else ()
    for key in required:
        value = data.get(key)
        if not isinstance(value,str) or not value.strip() or value.startswith("-"):
            raise ValueError("缺少有效的 "+key)
        args.extend(["--"+key,value.strip()])
    return args
