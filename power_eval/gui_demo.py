"""工作台只启动指定的本地 GUI 和外部 ROS 客户端。HTTP 身份匹配后才允许发指令。"""

import fcntl
import json
import os
import re
import shutil
import socket
import subprocess
import threading
import time
import uuid
from contextlib import contextmanager
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import urlopen

from .protocol import ROOT, atomic_json

PORT, DOMAIN = 18772, 175
URL = f"http://127.0.0.1:{PORT}"
BUTTON = "cab_01/btn_05"
FILES = {
    "acceptance.json",
    "http_transcript.json",
    "before.json",
    "after_1.json",
    "after_2.json",
}


class DemoBusy(ValueError):
    """演示专用窗口或客户端尚未就绪。"""


def read(path):
    if path.is_file():
        return json.loads(path.read_text(encoding="utf-8"))
    return {}


def proc_id(pid):
    try:
        state = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        if state[0] not in ("Z", "X"):
            return state[19]
    except (OSError, IndexError):
        pass
    return None


def alive(record):
    return bool(record.get("birth") and proc_id(record["pid"]) == record["birth"])


def last_error(file):
    if not file.is_file():
        return ""
    with file.open("rb") as stream:
        stream.seek(max(0, os.fstat(stream.fileno()).st_size - 12000))
        lines = stream.read().decode(errors="replace").splitlines()
    for line in reversed(lines):
        if line.startswith(
            (
                "RuntimeError:",
                "ValueError:",
                "TimeoutError:",
                "AssertionError",
                "OSError:",
                "ConnectionError:",
            )
        ):
            return line.split(":", 1)[-1].strip() or "该次动作未通过验收。"
    return ""


def launch(cmd, directory, log_name, graphical=False, *, ros_profile=None):
    env = os.environ.copy()
    env["ROS_LOCALHOST_ONLY"] = "0" if ros_profile else "1"
    if ros_profile:
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(ros_profile)
    log = directory / log_name
    runtime = Path(env.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"))
    if shutil.which("systemd-run") and (runtime / "bus").is_socket():
        env.setdefault("XDG_RUNTIME_DIR", str(runtime))
        env.setdefault("DBUS_SESSION_BUS_ADDRESS", f"unix:path={runtime}/bus")
        unit = "routemanager-btn05-" + uuid.uuid4().hex
        args = [
            "systemd-run",
            "--user",
            "--quiet",
            "--collect",
            "--service-type=exec",
            "--unit=" + unit,
            "--working-directory=" + str(ROOT),
            "--property=StandardOutput=append:" + str(log),
            "--property=StandardError=inherit",
            "--setenv=ROS_LOCALHOST_ONLY=" + env["ROS_LOCALHOST_ONLY"],
        ]
        if ros_profile:
            args.append("--setenv=FASTRTPS_DEFAULT_PROFILES_FILE=" + str(ros_profile))
        if graphical:
            args.extend(
                "--setenv=" + key + "=" + env[key]
                for key in ("DISPLAY", "XAUTHORITY")
                if env.get(key)
            )
        started = subprocess.run(
            [*args, "--", *cmd],
            env=env,
            capture_output=True,
            text=True,
            timeout=12,
            check=False,
        )
        if started.returncode:
            raise OSError(started.stderr.strip() or "用户桌面服务启动失败")
        result = subprocess.run(
            ["systemctl", "--user", "show", "--value", "-p", "MainPID", unit],
            env=env,
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
        pid = int(result.stdout.strip() or "0")
    else:
        if graphical and not env.get("DISPLAY"):
            raise OSError("此服务未连接桌面，请在 Ubuntu 桌面终端启动演示。")
        with log.open("a") as stream:
            child = subprocess.Popen(
                cmd,
                env=env,
                cwd=ROOT,
                stdout=stream,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        threading.Thread(target=child.wait, daemon=True).start()
        pid = child.pid
    birth = proc_id(pid)
    if not birth:
        raise OSError(last_error(log) or "进程已退出，请查看 " + str(log))
    return {"pid": pid, "birth": birth}


class GuiDemo:
    def __init__(
        self,
        root=None,
        *,
        scene=None,
        layout=None,
        port=PORT,
        domain=DOMAIN,
        media_prefix="/gui-demo-assets/",
        robot_cameras=False,
        lan_address=None,
        ros_tcp_port=18775,
        asset_package=None,
        rgbd_mode="individual",
    ):
        self.port, self.domain = port, domain
        self.url = f"http://127.0.0.1:{port}"
        self.scene, self.layout = scene, layout
        self.media_prefix = media_prefix
        self.robot_cameras = robot_cameras
        self.lan_address = lan_address
        self.ros_tcp_port = ros_tcp_port
        self.asset_package = asset_package
        self.rgbd_mode = rgbd_mode
        self.root = Path(root or ROOT / "outputs/btn05_web_demo").resolve()

    @contextmanager
    def exclusive(self):
        self.root.mkdir(parents=True, exist_ok=True)
        with (self.root / ".lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            yield

    def current(self):
        return read(self.root / "session.json")

    def session_dir(self, key):
        if not isinstance(key, str) or not re.fullmatch(r"[0-9a-f]{32}", key):
            raise ValueError("无效的窗口标识")
        return self.root / key

    def query(self,path):
        with urlopen(self.url + path, timeout=1.5) as response:
            return json.load(response)

    def connected(self, session):
        if not alive(session):
            return False
        try:
            identity = self.query("/viewer/session")
        except (URLError, OSError, ValueError):
            return False
        instance = self.session_dir(session["key"]) / "instance"
        return (
            identity.get("pid") == session["pid"]
            and identity == read(instance / "interfaces.json").get("viewer")
            and (instance / "viewport.json").is_file()
        )

    def open(self):
        with self.exclusive():
            session = self.current()
            if alive(session):
                instance = self.session_dir(session["key"]) / "instance"
                if instance.is_dir():
                    (instance / "focus").touch()
                return
            if session:
                previous = self.session_dir(session["key"])
                old_run = read(previous / "run.json")
                if alive(old_run):
                    (previous / "runs" / old_run["key"] / "STOP").touch()
            with socket.socket() as sock:
                if sock.connect_ex(("127.0.0.1", self.port)) == 0:
                    raise DemoBusy(f"端口 {self.port} 正被其他实例占用，请先核对该端口。")
            key = uuid.uuid4().hex
            folder = self.session_dir(key)
            folder.mkdir()
            cmd = [
                str(ROOT / "scripts/run_unified_sim.sh"),
                "--gui",
                *([] if self.robot_cameras else ["--no-robot-cameras"]),
                *(["--rgbd-mode", self.rgbd_mode] if self.rgbd_mode != "individual" else []),
                "--domain",
                str(self.domain),
                "--port",
                str(self.port),
                "--output",
                str(folder / "instance"),
            ]
            if self.scene is not None:
                cmd.extend(
                    (
                        "--scene",
                        str(self.scene.resolve(strict=True)),
                        "--layout",
                        str(self.layout.resolve(strict=True)),
                    )
                )
            if self.lan_address:
                cmd.extend(("--lan-address", str(self.lan_address), "--ros-tcp-port", str(self.ros_tcp_port)))
                if self.asset_package:
                    cmd.extend(("--asset-package", str(self.asset_package)))
            worker = launch(cmd, folder, "isaac.log", graphical=True)
            atomic_json(self.root / "session.json", {"key": key, **worker})

    def require_session(self, key):
        current = self.current()
        if current.get("key") != key or not self.connected(current):
            raise DemoBusy("当前 Isaac 窗口尚未就绪或已经关闭，请重新连接。")
        return self.session_dir(key)

    def start(self, key):
        with self.exclusive():
            folder = self.require_session(key)
            if alive(read(folder / "run.json")):
                raise DemoBusy("这个窗口已经在执行一条演示指令。")
            if self.query("/sim/status").get("safety") != "NORMAL":
                raise DemoBusy("仿真实例当前不允许执行。")
            run = uuid.uuid4().hex
            job = folder / "runs" / run
            job.mkdir(parents=True)
            cmd = [
                str(ROOT / "scripts/run_unified_client.sh"),
                "accept_btn05",
                "--interfaces",
                str(folder / "instance/interfaces.json"),
                "--output",
                str(job / "evidence"),
                "--continuous-press",
                "--stop-file",
                str(job / "STOP"),
                "--seed",
                "42",
            ]
            profile = folder / "instance/ros2.xml" if self.lan_address else None
            worker = launch(cmd, job, "client.log", ros_profile=profile)
            atomic_json(folder / "run.json", {"key": run, **worker})
            view_request = folder / "instance/view_request.json"
            if read(view_request).get("view") in ("conveyor", "receiving", "row", "gallery"):
                atomic_json(view_request, {"view": "auto"})
            (folder / "instance/focus").touch()
            return run

    def stop(self, key, job_id):
        with self.exclusive():
            if self.current().get("key") != key:
                raise DemoBusy("窗口已更换")
            folder = self.session_dir(key)
            run = read(folder / "run.json")
            if run.get("key") != job_id or not alive(run):
                raise DemoBusy("本次指令已结束")
            (folder / "runs" / job_id / "STOP").touch()

    def view(self, key, view):
        if view not in ("auto", "side", "button", "conveyor", "receiving", "row", "gallery"):
            raise ValueError("未知视角")
        with self.exclusive():
            folder = self.require_session(key)
            atomic_json(folder / "instance/view_request.json", {"view": view})

    def state(self, watch_viewport=False):
        session = self.current()
        result = {
            "window": "closed",
            "session": session.get("key"),
            "domain": self.domain,
            "port": self.port,
            "job": None,
        }
        if not session:
            return result
        folder = self.session_dir(session["key"])
        instance = folder / "instance"
        gui_alive = alive(session)
        if gui_alive:
            result["window"] = "opening"
            if watch_viewport and instance.is_dir():
                watch = instance / "watch"
                if not watch.exists() or time.time() - watch.stat().st_mtime > 2:
                    watch.touch()
            if self.connected(session):
                result["window"] = "ready"
                try:
                    safety = self.query("/sim/status")
                    truth = self.query("/sim/ground_truth?object_ids=cab_01%2Fbtn_05")
                    if self.scene is not None:
                        spare = self.query("/sim/ground_truth?object_ids=d3_01")
                        result["d3_pose"] = spare["objects"][0]["pose"]
                    result["safety"] = safety["safety"]
                    result["error"] = safety["error"]
                    result["truth"] = {
                        "episode": truth["episode_id"],
                        "state": truth["objects"][0]["state"],
                        "events": truth["events"],
                    }
                except (URLError, OSError, KeyError, IndexError):
                    result["window"] = "syncing"
                result["viewport"] = read(instance / "viewport.json")
                try:
                    view = self.query("/viewer/state")
                    if view.get("viewport"):
                        result["viewport"] = view["viewport"]
                        result["stream"] = (
                            f"{self.media_prefix}{session['key']}/live.mjpg"
                        )
                    result["performance"] = view.get("performance")
                except (OSError, ValueError):
                    pass
                result["camera_streams"] = read(instance / "interfaces.json").get(
                    "camera_streams", "continuous"
                )
        else:
            result["error"] = last_error(folder / "isaac.log")
        run = read(folder / "run.json")
        if run:
            directory = folder / "runs" / run["key"]
            evidence = directory / "evidence"
            summary = read(evidence / "acceptance.json")
            phase = read(evidence / "progress.json").get("phase", "正在连接 ROS 话题")
            stopped = (directory / "STOP").exists()
            if summary.get("passed"):
                status, phase = "passed", "两次按压及松手均已通过"
            elif stopped:
                status, phase = (
                    ("stopping", "正在停发指令")
                    if alive(run)
                    else ("stopped", "已停发指令")
                )
            elif alive(run) and gui_alive:
                status = "running"
            else:
                status, phase = (
                    "failed",
                    last_error(directory / "client.log")
                    or "演示进程已退出，请重新运行。",
                )
            result["job"] = {
                "id": run["key"],
                "state": status,
                "phase": phase,
                "episode": summary.get("episode_id")
                or read(evidence / "before.json").get("episode_id"),
                "transcript": (evidence / "http_transcript.json").is_file(),
                "events": summary.get("events", []),
            }
        return result

    def live_stream(self, key):
        folder = self.require_session(key)
        ident = read(folder / "instance/interfaces.json")["viewer"]["id"]
        if not re.fullmatch(r"[0-9a-f]{32}", ident):
            raise ValueError("窗口身份无效")
        return urlopen(self.url + "/viewer/stream.mjpg?session=" + ident, timeout=7)

    def media(self, parts):
        if len(parts) == 2 and parts[1] == "viewport.jpg":
            target, mime = (
                self.session_dir(parts[0]) / "instance/viewport.jpg",
                "image/jpeg",
            )
        elif (
            len(parts) == 3
            and parts[2] in FILES
            and re.fullmatch(r"[0-9a-f]{32}", parts[1])
        ):
            target, mime = (
                self.session_dir(parts[0]) / "runs" / parts[1] / "evidence" / parts[2],
                "application/json; charset=utf-8",
            )
        else:
            raise ValueError("无效的演示记录")
        target = target.resolve(strict=True)
        if not target.is_relative_to(self.root) or not target.is_file():
            raise ValueError("无效的演示记录")
        return target, mime


def main():
    """桌面快捷入口；每次从同一个工作台打开或唤回演示实例。"""
    import argparse
    import webbrowser
    from urllib.request import Request

    parser = argparse.ArgumentParser(description="打开 H012 原动力柜演示窗口和测评网页")
    parser.add_argument("--port", type=int, default=18768, help="测评网站端口")
    parser.add_argument(
        "--no-browser", action="store_true", help="只打开 Isaac 窗口并打印网页链接"
    )
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("无效的网站端口")
    base = f"http://127.0.0.1:{args.port}"
    with socket.socket() as sock:
        listening = sock.connect_ex(("127.0.0.1", args.port)) == 0
    if not listening:
        directory = GuiDemo().root
        directory.mkdir(parents=True, exist_ok=True)
        launch(
            [
                str(ROOT / "scripts/run_power_eval.sh"),
                "serve",
                "--port",
                str(args.port),
            ],
            directory,
            "web.log",
            graphical=True,
        )
    for _ in range(80):
        try:
            with urlopen(base + "/api/jobs", timeout=1) as response:
                if json.load(response).get("product") != "RouteManager.PowerEval":
                    raise RuntimeError("该端口并非 RouteManager 测评工作台")
            break
        except URLError:
            time.sleep(0.15)
    else:
        raise RuntimeError("测评网站未能启动")
    request = Request(
        base + "/api/gui-demo/open",
        data=b"{}",
        headers={"Content-Type": "application/json"},
    )
    try:
        with urlopen(request, timeout=18) as response:
            if not json.load(response).get("ok"):
                raise RuntimeError("Isaac 窗口启动失败")
    except HTTPError as exc:
        try:
            detail = json.load(exc).get("error", str(exc))
        except ValueError:
            detail = str(exc)
        raise SystemExit(f"演示窗口未就绪。{detail}") from exc
    site = base + "/factory/demo"
    print("打开", site, "，待窗口就绪后点击「连续按两次 Btn05」。", flush=True)
    if not args.no_browser:
        webbrowser.open(site)


if __name__ == "__main__":
    main()
