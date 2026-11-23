import argparse
import json
from pathlib import Path

from .protocol import DEFAULT_HORIZON, LANGUAGE, SEEDS, TASKS, atomic_json


def positive(s):
    value = int(s)
    if value < 1:
        raise argparse.ArgumentTypeError("需要正整数")
    return value


def seed_value(s):
    value = int(s)
    if not 0 <= value < 2**32:
        raise argparse.ArgumentTypeError("种子范围为 0 至 2³²−1")
    return value


def main(argv=None):
    p = argparse.ArgumentParser(description="RouteManager 电力操作统一评测")
    cmd = p.add_subparsers(dest="command", required=True)
    from . import d3
    d3.setup(cmd.add_parser("d3", help="H012 整机在 D3 储能旋钮上评测与采集"),positive,seed_value)
    replay = cmd.add_parser("d3-replay",help="从已封存的 D3 轨迹生成三维回放")
    replay.add_argument("dataset",type=Path)
    replay.add_argument("--episode")
    replay.add_argument("--output",type=Path,required=True)
    review = cmd.add_parser("review",help="从已封存 HDF5 生成离线同步回放与区间标注页")
    review.add_argument("dataset",type=Path)
    review.add_argument("--episode")
    review.add_argument("--output",type=Path,required=True)
    for name, helptext in (("plan","查看冻结的回合清单"),("run","运行原生 H012 策略评测")):
        sub = cmd.add_parser(name, help=helptext)
        sub.add_argument("--tasks", nargs="+", choices=TASKS, default=list(TASKS))
        sub.add_argument("--language", nargs="+", choices=LANGUAGE, default=["canonical"])
        sub.add_argument("--seeds", type=seed_value, nargs="+", default=list(SEEDS))
        sub.add_argument("--repeats", type=positive, default=2)
        if name == "run":
            sub.add_argument("--policy", choices=("reference","hold","wrong","http","lerobot"), default="reference")
            sub.add_argument("--endpoint", help="HTTP 策略服务的完整 URL")
            sub.add_argument("--model-id", help="策略服务器返回的模型版本")
            sub.add_argument("--checkpoint", type=Path, help="本机 LeRobot 权重目录")
            sub.add_argument("--model-device", default="cuda")
            sub.add_argument("--action-mode", choices=("joint","ee"), default="joint")
            sub.add_argument("--rgb", action="store_true", help="同步前视与腕部 RGB")
            sub.add_argument("--initial", choices=("nominal","perturbed"), default="nominal")
            sub.add_argument("--disturbance", choices=("none","joint_offset"), default="none")
            sub.add_argument("--background", choices=("fixed","photos","3d"), default="fixed")
            sub.add_argument("--photos", type=Path)
            sub.add_argument("--factory-plan", type=Path)
            sub.add_argument("--training", type=Path, help="训练数据、模型和预算记录 JSON")
            sub.add_argument("--robot-usd", type=Path)
            sub.add_argument("--horizon", type=positive, default=DEFAULT_HORIZON)
            sub.add_argument("--output", type=Path)
            sub.add_argument("--resume", action="store_true", help="按已有清单续跑未评分回合")
    rep = cmd.add_parser("report", help="从实测逐回合记录重建报告")
    rep.add_argument("directory", type=Path)
    comp = cmd.add_parser("compare", help="在相同测试清单上做配对比较")
    comp.add_argument("left", type=Path)
    comp.add_argument("right", type=Path)
    comp.add_argument("--vary", default="policy", choices=("policy","eval_background","eval_initial","language","disturbance",
        "collection_background","training_initial","vr","filter","action_mode"))
    comp.add_argument("--output", type=Path)
    web = cmd.add_parser("serve", help="打开本机中文评测工作台")
    web.add_argument("--port", type=int, default=18768)
    web.add_argument("--open", action="store_true")
    smoke = cmd.add_parser("hub-smoke", help="通过官方 LeRobot EnvHub 验证双路图像、六维动作和超时")
    smoke.add_argument("provider", choices=("h012","so101"))
    smoke.add_argument("--seed", type=seed_value, default=2901)
    smoke.add_argument("--output", type=Path)
    verify_cmd = cmd.add_parser("verify", help="原生验证双路成像随臂运动、渲染不步进和两钮顺序接触")
    verify_cmd.add_argument("--output",type=Path)
    args = p.parse_args(argv)
    if args.command == "review":
        from scripts.review_human_episode import build
        print(build(args.dataset,args.episode,args.output))
        return
    if args.command == "d3-replay":
        from .d3_replay import run as replay_d3
        replay_d3(args)
        return
    if args.command == "d3":
        print(json.dumps(d3.run(args),ensure_ascii=False,indent=2))
        return
    if args.command == "verify":
        from .validate import verify
        verify(args.output)
        return
    if args.command == "hub-smoke":
        from .integrations import hub_smoke
        hub_smoke(args.provider,args.seed,args.output)
        return
    if args.command == "serve":
        from .web import serve
        serve(args.port, args.open)
        return
    if args.command in ("plan","run"):
        from .runner import plan, run
        if args.command == "run":
            if args.resume and not args.output:
                p.error("续跑需要 --output 指定已有目录")
            run(args)
            return
        result = plan(args)
    elif args.command == "report":
        from .report import write_report
        result = write_report(args.directory)
    else:
        from .report import compare
        result = compare(args.left, args.right, args.vary)
        if args.output:
            atomic_json(args.output, result)
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
