#!/usr/bin/env python3
"""在解压目录启动礼嘉实例，查询 D3，外控 H012 双按并保留同一回合的证据。"""

import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import ProxyHandler, build_opener

D3 = "d3_01"
BUTTON = "cab_01/btn_05"
HTTP = build_opener(ProxyHandler({}))


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def save(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def get(url):
    with HTTP.open(url, timeout=4) as response:
        return json.load(response)


def object_state(snapshot, object_id):
    return next(obj for obj in snapshot["objects"] if obj["id"] == object_id)


def wait_ready(process, manifest, base, args, scene_version):
    deadline = time.monotonic() + args.startup_timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"仿真进程已退出，退出码 {process.returncode}")
        if manifest.is_file():
            config = read(manifest)
            if (
                config["layout"]["scene_version"] != scene_version
                or config["http"] != {"host": "127.0.0.1", "port": args.port}
                or config["ros_domain_id"] != args.domain
            ):
                raise RuntimeError("本次生成的实例清单与启动参数不一致")
            try:
                state = get(base + "/sim/status")
            except HTTPError as exc:
                if exc.code != 503:
                    raise
            except (URLError, TimeoutError):
                pass
            else:
                if state != {"safety": "NORMAL", "error": ""}:
                    raise RuntimeError(f"仿真状态异常 {state}")
                return config
        time.sleep(0.6)
    raise TimeoutError(f"{args.startup_timeout} 秒内未就绪，请查看本次 sim.log")


def stop_child(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def client(root, env, instance, action, output, *extra, log=None):
    command = [
        "bash",
        str(root / "scripts/run_unified_client.sh"),
        action,
        "--interfaces",
        str(instance / "interfaces.json"),
        "--output",
        str(output),
        *extra,
    ]
    # 服务和动作客户端分别由 Isaac 的 Python 和系统 Humble 的 Python 启动。
    process = subprocess.Popen(command, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT)
    try:
        if process.wait() != 0:
            raise RuntimeError(f"{action} 未完成，请检查本次输出 {output.parent}")
    finally:
        stop_child(process)


def lamp(state):
    return "亮" if state["lit"] else "灭"


def press_state(state):
    return "按住" if state["pressed"] else "松开"


def confirm_result(folder, live, d3_first, config):
    proof = folder / "proof"
    report = read(proof / "acceptance.json")
    before, after_one, after_two = [
        read(proof / (label + ".json")) for label in ("before", "after_1", "after_2")
    ]
    episode = report["episode_id"]
    snapshots = (before, after_one, after_two, live)
    if not (
        report["passed"]
        and report["seed"] == 42
        and report["object"] == BUTTON
        and all(s["episode_id"] == episode and s["frame_id"] == "map" for s in snapshots)
    ):
        raise ValueError("回合、坐标系或按钮标识不一致")
    poses = [object_state(s, D3)["pose"] for s in (d3_first, live)]
    configured = next(d["pose"] for d in config["layout"]["devices"] if d["id"] == D3)
    for pose in poses:
        same_rotation = abs(sum(a * b for a, b in zip(pose["orientation"], configured["orientation"])))
        if math.dist(configured["position"], pose["position"]) > 1e-6 or abs(same_rotation - 1) > 1e-6:
            raise ValueError("D3 的接口位姿与本次部署的布置不符")
    events = live["events"]
    expected = [
        ("press", True, True),
        ("release", False, True),
        ("press", True, False),
        ("release", False, False),
    ]
    expected_states = [{"pressed": down, "lit": light} for _, down, light in expected]
    initial = {"pressed": False, "lit": False}
    if [object_state(s, BUTTON)["state"] for s in snapshots] != [
        initial,
        expected_states[1],
        expected_states[3],
        expected_states[3],
    ]:
        raise ValueError("按压前和两次松手后的快照与预期不符")
    if (
        report["events"] != events
        or len(events) != 4
        or before["events"]
        or after_one["events"] != events[:2]
        or after_two["events"] != events
    ):
        raise ValueError("现场查到的事件与客户端取得的本轮记录不一致")
    physical_file = folder / "instance" / "episodes" / episode / "physical_events.jsonl"
    physical = [json.loads(line) for line in physical_file.read_text().splitlines() if line.strip()]
    if len(physical) != 4:
        raise ValueError("物理子步记录未包含完整的两次按放")
    previous = initial
    last_stamp = -1
    for seq, (event, evidence, (action, _, _), state) in enumerate(
        zip(events, physical, expected, expected_states), 1
    ):
        stamp = event["stamp"]["sec"] * 10**9 + event["stamp"]["nanosec"]
        if (
            event["seq"] != seq
            or event["object_id"] != BUTTON
            or event["action"] != action
            or event["state_before"] != previous
            or event["state_after"] != state
            or stamp < last_stamp
            or any(
                evidence[key] != event[key]
                for key in ("seq", "object_id", "action", "stamp", "state_before", "state_after")
            )
            or evidence["emission"]["on"] != state["lit"]
        ):
            raise ValueError(f"第 {seq} 条事件的物理记录、灯态或顺序不符")
        if action == "press" and (evidence["stroke_mm"] < 4.5 or evidence["pad_impulse_Ns"] <= 0):
            raise ValueError("按下时未同时取得有效行程和指垫接触冲量")
        if action == "release" and evidence["stroke_mm"] > 0.5:
            raise ValueError("释放时按钮尚未回到释放阈值")
        previous, last_stamp = state, stamp
    return {
        "passed": True,
        "scene_version": config["layout"]["scene_version"],
        "seed": 42,
        "episode_id": episode,
        "frame_id": "map",
        "d3_pose": poses[-1],
        "button": BUTTON,
        "before": initial,
        "after_first_release": expected_states[1],
        "after_second_release": expected_states[3],
        "events": events,
        "press_strokes_mm": [physical[i]["stroke_mm"] for i in (0, 2)],
    }


def show(result):
    print(f"\n回合 {result['episode_id']}    按钮 {BUTTON}", flush=True)
    for title, key in (
        ("按压前", "before"),
        ("第一次松手后", "after_first_release"),
        ("第二次松手后", "after_second_release"),
    ):
        print(f"{title}    {press_state(result[key])}，灯{lamp(result[key])}")
    print("序号   仿真秒       动作       操作前 → 操作后")
    for e in result["events"]:
        t = e["stamp"]["sec"] + e["stamp"]["nanosec"] / 1.0e9
        a, b = e["state_before"], e["state_after"]
        print(
            f"{e['seq']:>2}    {t:>9.4f}    {e['action']:<8}   {press_state(a)}/{lamp(a)} → {press_state(b)}/{lamp(b)}"
        )
    print(
        "验收通过。两次按下时的实测行程为 "
        + "、".join(f"{v:.3f}" for v in result["press_strokes_mm"])
        + " 毫米。",
        flush=True,
    )


def run(args):
    root = Path(__file__).resolve().parent
    if not (root / "run.sh").is_file() or not (root / "scene/layout.json").is_file():
        raise ValueError("请把 demo.py 解压到礼嘉场景包内，和 run.sh 放在同一目录")
    if args.view and not os.environ.get("DISPLAY"):
        raise ValueError("--view 需要桌面 DISPLAY。在无显示器的 Linux 主机上执行 python demo.py")
    if args.check_interfaces and args.view:
        raise ValueError(
            "--check-interfaces 需要七路机载相机，请单独执行 python demo.py --check-interfaces"
        )
    env = os.environ.copy()
    for name in ("LD_LIBRARY_PATH", "PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV", "PYTHONOPTIMIZE"):
        env.pop(name, None)
    env.update(
        ISAAC_PYTHON=os.environ.get("ISAAC_PYTHON") or sys.executable,
        ROS_DOMAIN_ID=str(args.domain),
        ROS_LOCALHOST_ONLY="1",
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        FASTRTPS_DEFAULT_PROFILES_FILE=str(root / "power_eval/unified/fastdds.xml"),
        NO_PROXY="127.0.0.1,localhost",
        no_proxy="127.0.0.1,localhost",
        PYTHONUNBUFFERED="1",
    )
    probe = (
        "import sys; from importlib.metadata import version; v=version('isaacsim'); "
        "print('Isaac Sim',v,'|',sys.executable); "
        "sys.exit(0 if v.split('.')[:2]==['6','2'] and sys.version_info[:2]==(3,12) else 1)"
    )
    if subprocess.run([env["ISAAC_PYTHON"], "-c", probe], cwd=root, env=env, check=False).returncode:
        raise RuntimeError(
            "请激活 Isaac Sim 6.2 / Python 3.12，或将 ISAAC_PYTHON 设为本机该环境的解释器"
        )
    if subprocess.run(
        ["bash", "scripts/run_unified_client.sh", "accept_btn05", "--help"],
        cwd=root,
        env=env,
        stdout=subprocess.DEVNULL,
        check=False,
    ).returncode:
        raise RuntimeError("请检查系统 ROS 2 Humble，以及系统 Python 的 NumPy 和 SciPy")
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("127.0.0.1", args.port))
        except OSError as exc:
            raise OSError(
                f"HTTP 端口 {args.port} 无法使用。可通过 --port 和 --domain 选择另一对空闲值"
            ) from exc
    parent = root / "demo_runs"
    parent.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=parent))
    print(f"本次输出 {folder}", flush=True)
    base = f"http://127.0.0.1:{args.port}"
    instance, proof = folder / "instance", folder / "proof"
    # 直接调用场景包和 run.sh 共用的执行器，给实例只传一组端口和域号。
    startup = [
        "bash",
        "scripts/run_unified_sim.sh",
        "--scene",
        str(root / "scene/lijia_h012.usda"),
        "--layout",
        str(root / "scene/layout.json"),
        "--port",
        str(args.port),
        "--domain",
        str(args.domain),
        "--host",
        "127.0.0.1",
        "--output",
        str(instance),
    ]
    if args.view:
        startup.extend(("--gui", "--no-robot-cameras"))
    print(
        f"启动礼嘉仿真    {base}    ROS 域 {args.domain}    "
        + ("桌面观看模式" if args.view else "完整传感器模式"),
        flush=True,
    )
    with (folder / "sim.log").open("w") as log:
        server = subprocess.Popen(
            startup, cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        try:
            cfg = wait_ready(
                server,
                instance / "interfaces.json",
                base,
                args,
                read(root / "scene/layout.json")["scene_version"],
            )
            print("仿真已就绪，正在通过 HTTP 查询 D3。", flush=True)
            d3_first = get(base + "/sim/ground_truth?" + urlencode({"object_ids": D3}))
            save(folder / "d3_before.json", d3_first)
            pose = object_state(d3_first, D3)["pose"]
            print(
                f"D3  根原点 {d3_first['frame_id']}，XYZ {pose['position']} 米，四元数 xyzw {pose['orientation']}",
                flush=True,
            )
            if args.check_interfaces:
                print("验证完整传感器、运动与断流、暂停和急停恢复。", flush=True)
                client(root, env, instance, "check_sensors", folder / "sensors")
                client(
                    root,
                    env,
                    instance,
                    "check_controls",
                    folder / "controls.json",
                    "--local-instance-pid",
                    str(server.pid),
                )
                if not all(
                    read(p)["passed"]
                    for p in (folder / "sensors/ros_sensors.json", folder / "controls.json")
                ):
                    raise ValueError("扩展接口检查未通过")
            print(
                "固定种子 42。外部 Humble 客户端核对两次复位，随后驱动 H012 右臂连续按放 Btn05。",
                flush=True,
            )
            client(
                root,
                env,
                instance,
                "accept_btn05",
                proof,
                "--seed",
                "42",
                "--continuous-press",
                "--stop-file",
                str(folder / "STOP"),
            )
            live = get(
                base + "/sim/ground_truth?" + urlencode([("object_ids", D3), ("object_ids", BUTTON)])
            )
            save(folder / "ground_truth_after.json", live)
            result = confirm_result(folder, live, d3_first, cfg)
            result.update(
                http=base,
                ros_domain_id=args.domain,
                sensor_mode=cfg["camera_streams"],
                extra_checks=args.check_interfaces,
            )
            save(folder / "result.json", result)
            show(result)
            print(
                f"本次结果 {folder / 'result.json'}\nHTTP 请求与响应 {proof / 'http_transcript.json'}",
                flush=True,
            )
            if args.keep_open:
                print(
                    f"实例继续运行。可查询 {base}/sim/ground_truth ，在本终端按 Ctrl+C 结束。",
                    flush=True,
                )
                try:
                    server.wait()
                except KeyboardInterrupt:
                    pass
        finally:
            stop_child(server)
            print(f"本次仿真实例已结束。日志 {folder / 'sim.log'}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--view", action="store_true", help="打开 Isaac 窗口观看，关闭机载 RGB 和深度")
    parser.add_argument(
        "--keep-open", action="store_true", help="通过后保留仿真供继续查询，Ctrl+C 结束"
    )
    parser.add_argument(
        "--check-interfaces", action="store_true", help="先实测七路相机、双雷达、运动、断流与急停"
    )
    parser.add_argument("--port", type=int, default=18774, help="本次实例的本机 HTTP 端口，默认 18774")
    parser.add_argument(
        "--domain",
        type=int,
        default=os.environ.get("ROS_DOMAIN_ID", "177"),
        help="本次实例的 ROS 域，默认沿用 ROS_DOMAIN_ID，未设置时为 177",
    )
    parser.add_argument("--startup-timeout", type=int, default=600, help="首次加载等待秒数，默认 600")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not 0 <= args.domain <= 232 or args.startup_timeout <= 0:
        parser.error("端口应在 1..65535，ROS 域在 0..232，启动等待时间应大于零")

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        run(args)
    except KeyboardInterrupt:
        raise SystemExit("已中止本次演示")
    except (
        OSError,
        RuntimeError,
        ValueError,
        KeyError,
        StopIteration,
        subprocess.SubprocessError,
    ) as exc:
        raise SystemExit(f"演示未通过。{exc}") from exc


if __name__ == "__main__":
    main()
