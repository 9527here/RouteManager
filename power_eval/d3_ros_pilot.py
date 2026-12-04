"""同一套 H012/D3 026 规则下运行正例、静止和 ROS Agent，并在 PhysX 中重发已封存动作。"""

import argparse
import json
import os
import subprocess
import sys
import time
from contextlib import contextmanager, nullcontext
from pathlib import Path

import numpy as np

from .d3 import INSTRUCTION, TASK, asset_files, assets
from .protocol import ARENA_REV, PHYSICS_HZ, atomic_json, atomic_text, digest
from .report import read_json, table
from .runner import cancellation, now


POLICIES = {"reference": "参考脚本", "hold": "静止对照", "agent": "外部 ROS Agent"}
REPLAY_CODE = ("d3_world.py", "d3_rollout.py", "d3_pilot_record.py")


def manifest_for(args, package, robot, identity, source):
    modules = Path(__file__).parent
    scoring_files = [modules / name for name in (
        "d3_world.py", "d3_rollout.py", "d3_camera.py", "d3_pilot_ros.py",
        "d3_pilot_record.py", "d3_pilot_agent.py", "d3_ros_pilot.py",
    )]
    return {
        "schema": "routemanager.d3_ros_pilot/1.0", "scoring_protocol": "routemanager.d3_knob/v1",
        "task": TASK, "instruction": INSTRUCTION, "seed": args.seeds, "horizon": args.horizon,
        "physics_hz": PHYSICS_HZ, "control_hz": 30, "arena_revision": ARENA_REV,
        "source": {"package": str(package), "robot": str(robot)}, "identity": identity,
        "assets": {"cabinet": asset_files(package, package.rglob("*")),
                   "robot": asset_files(robot.parent, robot.parent.rglob("*"))},
        "code": asset_files(modules, scoring_files), "ros_domain_id": args.domain,
        "checkpoint": asset_files(args.checkpoint, args.checkpoint.rglob("*")) if args.checkpoint else {},
        "external_command": args.agent_command or None, "replay_source": str(source) if source else None,
    }


class ReplayPolicy:
    def __init__(self, rows):
        self.rows = rows

    def reset(self, *_):
        self.commands = iter(self.rows)

    def act(self, *_):
        row = next(self.commands, None)
        if row is None:
            raise RuntimeError("冻结动作序列已结束，本次没有重现原终止步")
        return np.array([*row["joints_rad"], row["width_m"]]), False


def load_actions(case, result):
    path = case / "actions.jsonl"
    if digest(path) != result["actions_sha256"]:
        raise ValueError(f"动作记录校验失败 {path}")
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    times = [row["stamp_ns"] for row in rows]
    if not times or any(b <= a or abs((b - a) - 1e9 / 30) > 1 for a, b in zip(times, times[1:])):
        raise ValueError(f"动作记录时间戳与 30 Hz 控制周期不一致 {path}")
    return rows


def replay_comparison(source, replay):
    if replay.get("status") != "scored":
        return {"match": False, "error": replay.get("error", replay["status"])}
    angle_delta = replay["final_angle_deg"] - source["final_angle_deg"]
    fields = ("success", "reason", "steps", "lamp_initial", "lamp_final", "forbidden_contacts")
    matches = all(source[k] == replay[k] for k in fields)
    return {"match": matches and bool(np.allclose(source["initial_q_rad"], replay["initial_q_rad"], rtol=0, atol=1e-5)),
            "final_angle_delta_deg": angle_delta}


def run_case(world, output, mode, spec, policy, stopped, ros=None, *, record_images=True):
    from .d3_pilot_record import PilotRecorder
    from .d3_rollout import execute

    case = output / spec["id"]
    case.mkdir(exist_ok=False)
    result = {**spec, "policy": mode, "started": now(), "status": "error", "reason": "error", "success": False}
    try:
        with PilotRecorder(world, case, ros, images=record_images) as recorder:
            result.update(execute(world, spec, policy, stopped, recorder))
        result["status"] = "interrupted" if result["reason"] == "interrupted" else "scored"
    except (OSError, ValueError, RuntimeError, TimeoutError) as exc:
        result["error"] = str(exc) or type(exc).__name__
    finally:
        actions = case / "actions.jsonl"
        if actions.is_file():
            result["actions_sha256"] = digest(actions)
        result["ended"] = now()
        atomic_json(case / "result.json", result)
    print(json.dumps({key: result[key] for key in ("id", "status", "reason", "success")}, ensure_ascii=False), flush=True)
    return result


@contextmanager
def external_agent(args, spec, output, setup, stopped):
    ready = output / f"{spec['id']}-ready"
    env = dict(os.environ, D3_PILOT_READY=str(ready), D3_PILOT_SETUP=str(setup),
               D3_PILOT_INSTRUCTION=spec["instruction"], D3_PILOT_POLICY_SEED=str(spec["policy_seed"]))
    command = args.agent_command or [sys.executable, "-m", "power_eval.d3_pilot_agent",
        "--domain", str(args.domain), "--checkpoint", str(args.checkpoint), "--device", args.model_device,
        "--setup", str(setup), "--ready", str(ready), "--seed", str(spec["policy_seed"]),
        "--instruction", spec["instruction"], "--horizon", str(spec["horizon"])]
    with (output / f"{spec['id']}-agent.log").open("w") as log:
        proc = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 90
            while not args.agent_command and not ready.is_file():
                if proc.poll() is not None or time.monotonic() >= deadline or stopped():
                    raise RuntimeError(f"外部 Agent 未就绪，查看 {log.name}")
                time.sleep(0.1)
            yield
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


def write_report(output, manifest, rows, replays, error=None):
    by_id = {row["id"]: row for row in replays}
    summary = {"schema": manifest["schema"], "original": rows, "replay": replays, "error": error}
    atomic_json(output / "summary.json", summary)
    body = []
    for row in rows or replays:
        paired = by_id.get(row["id"], {})
        compare = paired.get("comparison") or row.get("comparison") or {}
        body.append((POLICIES[row["policy"]], row["seed"], "通过" if row["success"] else row["reason"],
                     round(row["final_angle_deg"], 3) if "final_angle_deg" in row else "—",
                     "亮" if row.get("lamp_final") else ("灭" if "lamp_final" in row else "—"),
                     "一致" if compare.get("match") else ("有差异" if compare else "—")))
    html = '<!doctype html><meta charset="utf-8"><title>H012 D3 026 评测试点</title>'
    html += '<style>body{margin:2rem auto;max-width:58rem;padding:0 1rem;font:16px system-ui;line-height:1.6}'
    html += 'table{border-collapse:collapse;width:100%}th,td{text-align:left;padding:.5rem;border-bottom:1px solid #bbb}</style>'
    html += '<h1>H012 · D3 026 储能旋钮</h1><p>同一固定种子与物理评分规则。</p>'
    html += table(("策略", "种子", "判定", "终态角度（°）", "018 灯", "动作复跑"), body)
    html += '<p><a href="summary.json">完整结果</a> · <a href="manifest.json">冻结清单</a></p>'
    atomic_text(output / "report.html", html)


def run(args):
    if args.domain == 181 or not 0 <= args.domain <= 232:
        raise ValueError("026 试点必须使用隔离 ROS 域，正式域 181 禁用")
    if os.environ.get("ROS_DOMAIN_ID", str(args.domain)) != str(args.domain):
        raise ValueError("ROS_DOMAIN_ID 与命令行隔离域不一致")
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1")
    source = args.replay_from.resolve(strict=True) if args.replay_from else None
    original = read_json(source / "manifest.json") if source else None
    if original:
        args.seeds, args.horizon = original["seed"], original["horizon"]
    if not args.seeds or len(set(args.seeds)) != len(args.seeds) or any(not 0 <= seed < 2**32 for seed in args.seeds) or args.horizon < 1:
        raise ValueError("种子须唯一且在 uint32 范围内，步数须为正")
    if not source and bool(args.checkpoint) == bool(args.agent_command):
        raise ValueError("请选择既有 ACT checkpoint 或明确的外部 Agent 启动命令")
    if args.checkpoint:
        args.checkpoint = args.checkpoint.resolve(strict=True)
    package, robot, identity = assets(args.package or (original and original["source"]["package"]),
                                      args.robot_usd or (original and original["source"]["robot"]))
    if not identity["package_ready"]:
        raise ValueError("D3 试点需要与验收记录匹配的柜体和 H012")
    output = args.output.resolve()
    manifest = manifest_for(args, package, robot, identity, source)
    if original:
        same_task = all(original[key] == manifest[key] for key in ("schema", "assets", "scoring_protocol", "arena_revision"))
        same_scoring_code = all(original["code"][name] == manifest["code"][name] for name in REPLAY_CODE)
        if not same_task or not same_scoring_code:
            raise ValueError("模型包或评分器与冻结的动作批次不一致")
    output.mkdir(parents=True, exist_ok=False)
    atomic_json(output / "manifest.json", manifest)
    from .env import boot

    app = world = ros = None
    rows, replays = [], []
    error = None
    try:
        with cancellation() as flag:
            def stopped():
                return flag[0] or (output / "STOP").exists()

            app = boot()
            from .d3_world import KnobWorld

            world = KnobWorld(app, package, robot, output / "workcell.usda", rgb=not source)
            if not source:
                sys.path.insert(0, os.environ["H012_ROS_BINDINGS"])
                from .d3_pilot_ros import PilotROS

                ros = PilotROS(world)
                setup = output / "ros_setup.json"
                atomic_json(setup, {"domain": args.domain, "gripper": world.model,
                                    "cameras": {role: {"width": 640, "height": 480, "publishing": True, "depth": False}
                                                for role in ("chest", "right_wrist")}})
                for seed in args.seeds:
                    for mode in POLICIES:
                        if stopped():
                            break
                        spec = {"id": f"{mode}-s{seed}", "task": TASK, "seed": seed, "horizon": args.horizon,
                                "instruction": INSTRUCTION, "policy_seed": int(np.random.SeedSequence([seed, 1]).generate_state(1)[0])}
                        ros.start_case(mode == "agent")
                        session = external_agent(args, spec, output, setup, stopped) if mode == "agent" else nullcontext()
                        with session:
                            rows.append(run_case(world, output, mode, spec, ros if mode == "agent" else mode, stopped, ros))
                        write_report(output, manifest, rows, replays)
            frozen_dir = source or output
            originals = (read_json(source / "summary.json")["original"] if source else rows)
            replay_dir = output / "replays"
            replay_dir.mkdir()
            for row in originals:
                if stopped() or row["status"] != "scored":
                    continue
                policy = ReplayPolicy(load_actions(frozen_dir / row["id"], row))
                spec = {key: row[key] for key in ("id", "task", "seed", "horizon", "instruction", "policy_seed")}
                result = run_case(world, replay_dir, row["policy"], spec, policy, stopped, record_images=False)
                result["comparison"] = replay_comparison(row, result)
                atomic_json(replay_dir / row["id"] / "result.json", result)
                replays.append(result)
                write_report(output, manifest, rows, replays)
            if not stopped():
                planned = len(args.seeds) * len(POLICIES)
                if (len(originals) != planned or len(replays) != planned
                        or any(not row["comparison"]["match"] for row in replays)):
                    raise RuntimeError("026 试验含未复现的回合，详见逐回合结果")
    except Exception as exc:
        error = str(exc) or type(exc).__name__
        raise
    finally:
        write_report(output, manifest, rows, replays, error)
        if ros is not None:
            ros.close()
        if world is not None:
            world.close()
        if app is not None:
            app.close(exit_code=int(error is not None))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", type=Path)
    parser.add_argument("--robot-usd", type=Path)
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--model-device", default="cuda")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--domain", type=int, default=186)
    parser.add_argument("--seeds", type=int, nargs="+", default=[72001])
    parser.add_argument("--horizon", type=int, default=310)
    parser.add_argument("--replay-from", type=Path)
    parser.add_argument("--agent-command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if args.package is None and args.replay_from is None:
        parser.error("首轮需显式指定封存的 D3 模型包")
    run(args)


if __name__ == "__main__":
    main()
