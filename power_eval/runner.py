"""一次启动 Kit，按冻结清单逐回合重置、评分并落盘。"""
import datetime as dt
import fcntl
import hashlib
import json
import signal
import traceback
import platform
import os
from importlib.metadata import version
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np

from .protocol import (ARENA_REV, ASSETS, BUTTONS, CONTROL_HZ, PHYSICS_HZ, PROTOCOL,
                       ROOT, atomic_json, digest, episodes, robot_asset)
from .report import read_json, write_report


def now():
    return dt.datetime.now().astimezone().isoformat(timespec="milliseconds")


def plan(args):
    specs = list(episodes(args.tasks, args.language, args.seeds, args.repeats))
    if not specs or len({x["id"] for x in specs}) != len(specs):
        raise ValueError("任务、指令、种子不可重复，重复试验请用 --repeats")
    return specs


def background_spec(args):
    if args.background == "fixed":
        return None, {"mode": "fixed"}
    if args.background == "photos":
        from .photos import workshop_photos
        folder = Path(args.photos).resolve(strict=True) if args.photos else workshop_photos()
        hashes = {}
        for face in ("px","nx","py","ny","pz","nz"):
            matches = [p for p in folder.iterdir() if p.stem == face and p.suffix.lower() in (".png",".jpg",".jpeg")]
            if len(matches) != 1:
                raise ValueError(f"缺少或重复的图片面 {face}")
            hashes[face] = digest(matches[0])
        return ("photos", folder), {"mode": "photos", "faces": hashes, "source_directory": str(folder)}
    if args.factory_plan:
        file = Path(args.factory_plan).resolve(strict=True)
    else:
        pool = sorted((ROOT/"outputs/view_randomization/nvidia_factories").glob("*/plan.json"))
        if not pool:
            raise ValueError("三维背景需要已缓存的工厂场景，请指定 --factory-plan")
        file = pool[0]
    data = read_json(file)
    if digest(data["scene_path"]) != data["scene_sha256"]:
        raise ValueError("工厂背景 USD 哈希与布局清单不同")
    return ("3d", file), {"mode": "3d", "plan_sha256": digest(file), "scene_sha256": data["scene_sha256"]}


def manifest_for(args, specs, robot, background):
    training = read_json(args.training) if args.training else {}
    if not isinstance(training, dict):
        raise ValueError("训练记录应为 JSON 对象")
    for key in ("effective_samples", "training_steps"):
        if key in training and (type(training[key]) is not int or training[key] < 1):
            raise ValueError(f"{key} 应为正整数")
    if "action_mode" in training and training["action_mode"] != args.action_mode:
        raise ValueError("训练记录中的动作表示与所选策略接口不同")
    split = check_split(training, specs)
    source = hashlib.sha256()
    for name in ("protocol","kinematics","arena_runtime","env","world","visuals","wrist_preview","photos","policies","integrations","runner"):
        source.update((ROOT/"power_eval"/f"{name}.py").read_bytes())
    policy_id = args.policy
    if args.policy == "http":
        if not args.endpoint or not args.model_id:
            raise ValueError("HTTP 策略需要 --endpoint 和 --model-id")
        policy_id = args.model_id
    elif args.policy == "lerobot":
        if not args.checkpoint:
            raise ValueError("LeRobot 策略需要 --checkpoint")
        ckpt = Path(args.checkpoint).resolve(strict=True)
        files = {str(p.relative_to(ckpt)): digest(p) for p in sorted(ckpt.rglob("*"))
                 if p.is_file() and p.suffix in (".safetensors",".json",".bin",".model",".txt")}
        if not files or not any(k.endswith((".safetensors",".bin")) for k in files):
            raise ValueError("checkpoint 目录缺少策略权重")
        policy_id = "lerobot/"+hashlib.sha256(json.dumps(files,sort_keys=True).encode()).hexdigest()
    return {"protocol": PROTOCOL, "arena_revision": ARENA_REV, "code_sha256": source.hexdigest(),
            "embodiment": "H012 固定基座单右臂 RM65 / CTAG2F120", "execution_mode": "robot_contact",
            "robot_usd": str(robot), "assets": {"robot": digest(robot), "profile": digest(ASSETS/"reference_profile.json"),
                **{k: digest(ASSETS/(v+".usda")) for k,v in BUTTONS.items()}},
            "runtime": {"isaacsim":version("isaacsim"), "isaaclab_distribution":version("isaaclab"),
                        "gymnasium":version("gymnasium"), "python":platform.python_version(), "physics":"CPU PhysX"},
            "policy": args.policy, "policy_id": policy_id,
            "model_device": args.model_device if args.policy=="lerobot" else "remote" if args.policy=="http" else "cpu",
            "privileged_reference": args.policy in ("reference","wrong"), "training": training, "split_checks":split,
            "eval_initial": args.initial, "eval_background": background, "disturbance": args.disturbance,
            "action_mode": args.action_mode, "rgb": args.rgb, "horizon": args.horizon,
            "physics_hz": PHYSICS_HZ, "control_hz": CONTROL_HZ, "planned": len(specs),
            "seeds": args.seeds, "tasks": args.tasks, "language": args.language, "repeats": args.repeats,
            "thresholds": {"press_mm": 1000*read_json(ASSETS/"reference_profile.json")["button"]["switch_travel_m"],
                           "release_mm": .5, "retreat_mm": 12, "release_steps": 3}}


def check_split(training, specs):
    test = {x["seed"] for x in specs}
    sets = {}
    for key in ("train_seeds","validation_seeds"):
        if key not in training:
            continue
        values = training[key]
        if not isinstance(values,list) or any(type(x) is not int or x < 0 for x in values):
            raise ValueError(f"{key} 必须为非负整数列表")
        sets[key] = set(values)
        if sets[key] & test:
            raise ValueError(f"测试种子与 {key} 有交叉")
    if sets.get("train_seeds",set()) & sets.get("validation_seeds",set()):
        raise ValueError("训练与验证种子有交叉")
    heldout = {x["instruction"] for x in specs if x["language"] == "heldout"}
    if "training_instructions" in training:
        texts = training["training_instructions"]
        if not isinstance(texts,list) or not all(isinstance(s,str) for s in texts):
            raise ValueError("training_instructions 必须为指令文本列表")
        if heldout.intersection(texts):
            raise ValueError("留出指令出现在所登记的训练指令中")
    return {"seed_lists_checked":list(sets), "heldout_texts_checked":bool(heldout) and "training_instructions" in training}


@contextmanager
def evaluation_slot(stopped):
    # 延迟到资产交付的批次只在真正启动 Isaac 时占用评测工作台算力。
    base = ROOT/"outputs/power_eval"
    base.mkdir(parents=True,exist_ok=True)
    with (base/".simulator.lock").open("a") as lock:
        acquired = False
        while not stopped():
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                acquired = True
                break
            except BlockingIOError:
                time.sleep(.25)
        yield acquired


@contextmanager
def cancellation():
    flag = [False]
    def stop(signum, frame):
        flag[0] = True
    original = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        yield flag
    finally:
        for s, original_handler in original.items():
            signal.signal(s, original_handler)


def one_episode(env, policy, spec, args, stopped, out):
    from .policies import action_from_joints
    row = {**spec, "status": "error", "reason": "error", "success": False, "started": now(),
           "interventions": 0, "disturbance_observed": False, "policy_ms": [], "observation_to_physics_ms": []}
    try:
        obs, _ = env.reset(seed=spec["seed"], options=spec)
        row["initial_q_rad"] = env.world.reset_q.tolist()
        row["initial_pad_m"] = env.world.reset_tip.tolist()
        row["mount_registration_error_mm"] = env.world.mount_error_mm
        policy_seed = int(np.random.SeedSequence([spec["seed"], spec["repeat"]]).generate_state(1)[0])
        row["policy_seed"] = policy_seed
        policy.reset(obs, spec["instruction"], policy_seed)
        if args.rgb and spec == args.first_spec:
            from PIL import Image
            world = env.world
            previews = {**obs["pixels"], "wrist": world.camera_rig.capture_wrist(world.arm, world.sim)}
            for key, data in previews.items():
                Image.fromarray(data).save(out / f"initial_{key}.png")
        # 每次取观测前记墙钟。第一次策略初始化/证据图片保存不计入稳态控制延迟。
        obs = env._obs()
        observed_ns = env.observation_ns
        perturb_start = None
        last_assisted = False
        for step in range(args.horizon):
            if stopped():
                row.update(status="interrupted", reason="interrupted")
                break
            begin = time.perf_counter_ns()
            action, assisted = policy.act(obs, spec["instruction"])
            row["policy_ms"].append((time.perf_counter_ns()-begin)/1e6)
            row["interventions"] += int(assisted and not last_assisted)
            last_assisted = assisted
            if args.disturbance == "joint_offset" and 12 <= step < 18:
                if perturb_start is None:
                    perturb_start = env.world.q().copy()
                    row["disturbance_start_step"] = step
                diverted = perturb_start.copy()
                diverted[0] += .045
                action = action_from_joints(env, diverted)
            try:
                obs, _, terminated, truncated, info = env.step(action)
            except ValueError as error:
                # 只将动作契约错误计策略失败；渲染、物理或评分器异常由外层记作运行错误。
                from .env import InvalidAction
                if not isinstance(error, InvalidAction):
                    raise
                row.update(status="scored", reason="invalid_action", error=str(error))
                break
            row["observation_to_physics_ms"].append((env.world.effect_ns - observed_ns)/1e6)
            observed_ns = env.observation_ns
            row.update({k: v for k,v in info.items() if k not in ("reason","is_success")})
            if perturb_start is not None and 12 <= step < 18:
                shift = float(abs(env.world.q()[0] - perturb_start[0]))
                row["disturbance_displacement_rad"] = max(row.get("disturbance_displacement_rad", 0.), shift)
                row["disturbance_observed"] = row["disturbance_displacement_rad"] >= .02
            if terminated or truncated:
                row.update(status="scored", reason=info["reason"], success=info["is_success"])
                break
    except Exception as error:
        row["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        row["ended"] = now()
        atomic_json(out/"episodes"/(spec["id"]+".json"), row)
    return row


def run(args):
    from .env import PowerButtonEnv, boot
    from .policies import HTTPPolicy, LeRobotPolicy, ReferencePolicy
    specs = plan(args)
    args.first_spec = specs[0]
    if args.policy == "lerobot" and args.checkpoint:
        features = read_json(Path(args.checkpoint)/"config.json").get("input_features") or {}
        if any(k.startswith("observation.images.") for k in features):
            args.rgb = True
    robot = robot_asset(args.robot_usd)
    background, identity = background_spec(args)
    manifest = manifest_for(args, specs, robot, identity)
    out = args.output or ROOT/"outputs/power_eval"/dt.datetime.now().strftime("run_%Y%m%d_%H%M%S_%f")
    out = Path(out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    with (out/"run.lock").open("a") as lock, cancellation() as flag, evaluation_slot(
        lambda:flag[0] or (not args.resume and (out/"STOP").exists())
    ) as acquired:
        if not acquired:
            flag[0] = True
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        previous = out/"manifest.json"
        if previous.exists():
            if not args.resume or read_json(previous) != manifest:
                raise ValueError("已有批次，请选择新目录，或使用相同配置显式 --resume")
        else:
            if any(p.name not in {"run.lock","launcher.log","web_request.json","STOP"} for p in out.iterdir()):
                raise ValueError("输出目录已有其他文件，请使用独立批次目录")
            atomic_json(previous, manifest)
        if args.resume and (out/"STOP").exists():
            (out/"STOP").rename(out/f"stop_{time.time_ns()}.history")
        (out/"episodes").mkdir(exist_ok=True)
        def stopped():
            return flag[0] or (out/"STOP").exists()
        done = {p.stem for p in (out/"episodes").glob("*.json") if read_json(p)["status"] == "scored"}
        def status(state, **extra):
            atomic_json(out/"status.json", {"state": state, "scored": len(done), "planned": len(specs),
                                            "pid":os.getpid(),"updated": now(), **extra})
        print("评测目录", out, flush=True)
        app, env, exit_code = None, None, 0
        try:
            status("preparing")
            if len(done) < len(specs) and not stopped():
                if args.policy == "lerobot":
                    from .integrations import prepare_lerobot
                    prepare_lerobot()
                app = boot()
                env = PowerButtonEnv(app=app, robot=robot, rgb=args.rgb, action_mode=args.action_mode,
                                     horizon=args.horizon, perturbed=args.initial == "perturbed",
                                     background=background, scene_file=out/"workcell.usda")
                atomic_json(out/"workcell.json", {"background":env.world.background,
                    "physics_hz":1/env.world.sim.get_physics_dt(), "panel_center_m":env.world.panel_center.tolist(),
                    "press_axis":env.world.forward.tolist(),"button_centers_m":{k:v.tolist() for k,v in env.world.centers.items()}})
                if args.policy == "http":
                    policy = HTTPPolicy(args.endpoint, args.action_mode, args.model_id)
                elif args.policy == "lerobot":
                    policy = LeRobotPolicy(args.checkpoint, args.model_device)
                else:
                    policy = ReferencePolicy(env, args.policy)
                report_at = 0.
                for spec in specs:
                    if stopped():
                        break
                    if spec["id"] in done:
                        continue
                    record = out/"episodes"/(spec["id"]+".json")
                    if record.exists():
                        archive = out/"attempts"
                        archive.mkdir(exist_ok=True)
                        record.rename(archive/f"{record.stem}-{time.time_ns()}.json")
                    status("running", current=spec)
                    row = one_episode(env, policy, spec, args, stopped, out)
                    if row["status"] == "scored":
                        done.add(spec["id"])
                    if time.monotonic() >= report_at:
                        write_report(out, manifest)
                        report_at = time.monotonic() + 10
                    print(spec["id"], row["reason"], flush=True)
            write_report(out, manifest)
            status("completed" if len(done)==len(specs) else "interrupted")
            if len(done) != len(specs):
                exit_code = 130
        except Exception as error:
            exit_code = 1
            traceback.print_exc()
            write_report(out, manifest)
            status("error", error=f"{type(error).__name__}: {error}")
            raise
        finally:
            if env is not None:
                env.close()
            if app is not None:
                app.close(exit_code=exit_code)
        if exit_code:
            raise SystemExit(exit_code)
    return out
