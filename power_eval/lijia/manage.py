"""礼嘉评测实例的独立启停和固定种子复验。"""

import argparse
import fcntl
import json
import os
import signal
import socket
import subprocess
import tempfile
import time
from pathlib import Path
from urllib.error import URLError
from urllib.request import urlopen

from power_eval.gui_demo import alive, launch, read
from power_eval.protocol import ROOT, atomic_json

from . import DIRECTORY, DOMAIN, LAYOUT, PORT, SCENE


def start():
    folder = DIRECTORY.resolve()
    if not SCENE.is_file():
        raise FileNotFoundError("请先生成礼嘉场景")
    with (folder / ".instance.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        record = read(folder / "active.json")
        if alive(record):
            return record
        with socket.socket() as sock:
            if sock.connect_ex(("127.0.0.1", PORT)) == 0:
                raise RuntimeError(f"端口 {PORT} 已由其他进程占用")
        prefix = folder / "instances"
        prefix.mkdir(exist_ok=True)
        job = Path(tempfile.mkdtemp(prefix="full_", dir=prefix))
        cmd = [
            str(ROOT / "scripts/run_unified_sim.sh"),
            "--scene",
            str(SCENE.resolve()),
            "--layout",
            str(LAYOUT.resolve()),
            "--domain",
            str(DOMAIN),
            "--port",
            str(PORT),
            "--output",
            str(job / "instance"),
        ]
        worker = launch(cmd, job, "service.log")
        record = {
            **worker,
            "instance": str(job / "instance"),
            "role": "full",
            "domain": DOMAIN,
            "port": PORT,
        }
        atomic_json(folder / "active.json", record)
        return record


def readiness(record):
    if not alive(record):
        return None
    try:
        with urlopen(f"http://127.0.0.1:{record['port']}/sim/status", timeout=2) as response:
            return json.load(response)
    except (OSError, URLError, ValueError):
        return None


def wait_ready(record):
    deadline = time.monotonic() + 240
    while time.monotonic() < deadline and alive(record):
        status = readiness(record)
        if status is not None:
            return status
        time.sleep(0.6)
    raise SystemExit(
        "礼嘉实例尚未就绪，日志位于 " + str(Path(record["instance"]).parent / "service.log")
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("start", "status", "stop", "accept", "sensors", "controls"))
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    record = start() if args.action == "start" else read(DIRECTORY / "active.json")
    if args.action in ("start", "status"):
        print(
            json.dumps(
                {
                    **record,
                    "running": alive(record),
                    "sim_status": wait_ready(record) if args.action == "start" else readiness(record),
                },
                ensure_ascii=False,
            )
        )
        return
    if not alive(record):
        raise SystemExit("礼嘉完整接口实例未启动")
    if args.action == "stop":
        os.kill(record["pid"], signal.SIGTERM)
        return
    interface = Path(record["instance"]) / "interfaces.json"
    if not interface.is_file():
        raise SystemExit("Isaac 正在准备礼嘉工位，等待 /sim/status 可用")
    verification = DIRECTORY / "verification"
    verification.mkdir(exist_ok=True)
    wait_ready(record)
    if args.output is None:
        run_dir = Path(tempfile.mkdtemp(prefix=args.action + "_", dir=verification))
        output = run_dir / ("controls.json" if args.action == "controls" else "evidence")
    else:
        output = args.output
        if args.action == "controls" and output.is_dir():
            output = output / "controls.json"
    cmd = [
        str(ROOT / "scripts/run_unified_client.sh"),
        {"accept": "accept_btn05", "sensors": "check_sensors", "controls": "check_controls"}[
            args.action
        ],
        "--interfaces",
        str(interface),
        "--output",
        str(output),
    ]
    if args.action == "accept":
        cmd.extend(("--seed", "42", "--continuous-press"))
    subprocess.run(cmd, env={**os.environ, "ROS_LOCALHOST_ONLY": "1"}, check=True)


if __name__ == "__main__":
    main()
