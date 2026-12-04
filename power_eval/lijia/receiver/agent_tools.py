"""礼嘉 Agent 工具。每次调用由一个独立 CLI 进程处理，标准输出为单个 JSON。"""
import json
import math
import os
import socket
import subprocess
import sys
import tempfile
from pathlib import Path
from urllib.request import ProxyHandler, build_opener

SCENE = os.environ.get("LIJIA_SCENE", "3dgs")
STATIONS = {"3dgs": (18774, 177), "factory": (18784, 179), "factory-demand": (18794, 180)}
PORT, DOMAIN = STATIONS.get(SCENE, (None, None))
BASE = f"http://10.10.10.9:{PORT}"
BUTTON = "cab_01/btn_05"
HTTP = build_opener(ProxyHandler({}))


def get(path):
    if PORT is None:
        raise ValueError("LIJIA_SCENE 请选 3dgs、factory 或 factory-demand")
    with HTTP.open(BASE + path, timeout=15) as response:
        return response.read()


def get_json(path):
    return json.loads(get(path))


def control_profile(manifest):
    # 能绑定仿真服务器的接口地址，表示 Agent 在同一网络命名空间内。
    # 同机客户端用随包 SHM 配置和回环发现，局域网客户端取对应工位的 TCP 配置。
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.bind((manifest["http"]["host"], 0))
        except OSError:
            return get(manifest["ros2"]["client_profile"])
    return (Path(__file__).parent / "agent-images/agent_shm.xml").read_bytes()


def object_state(snapshot, identifier):
    matches = [item for item in snapshot["objects"] if item["id"] == identifier]
    if len(matches) != 1:
        raise ValueError(f"真值中需要恰好一个 {identifier}")
    return matches[0]


def get_d3_pose():
    snap = get_json("/sim/ground_truth?object_ids=d3_01")
    obj = object_state(snap, "d3_01")
    xyz, quat = obj["pose"]["position"], obj["pose"]["orientation"]
    if (snap["frame_id"] != "map" or not snap["episode_id"]
            or len(xyz) != 3 or len(quat) != 4 or not all(map(math.isfinite, xyz + quat))
            or not math.isclose(sum(v * v for v in quat), 1.0, abs_tol=1e-5)):
        raise ValueError("服务返回的回合、参考系或位姿无效")
    return {"ok": True, "object_id": obj["id"], "episode_id": snap["episode_id"],
            "stamp": snap["stamp"], "frame_id": "map", "position_m": xyz,
            "orientation_xyzw": quat}


def load_proof(directory, seed):
    def read(name):
        return json.loads((directory / (name + ".json")).read_text(encoding="utf-8"))

    report = read("acceptance")
    episode = report["episode_id"]
    events = report["events"]
    initial = {"pressed": False, "lit": False}
    expected = [
        ("press", {"pressed": True, "lit": True}),
        ("release", {"pressed": False, "lit": True}),
        ("press", {"pressed": True, "lit": False}),
        ("release", {"pressed": False, "lit": False}),
    ]
    if (report["passed"] is not True or report["object"] != BUTTON or not episode
            or report["seed"] != seed or len(events) != 4):
        raise ValueError("验收报告缺少本次双按的成功记录")
    previous, last_ns = initial, -1
    for seq, (event, (action, state)) in enumerate(zip(events, expected), start=1):
        stamp = event["stamp"]
        ns = stamp["sec"] * 10**9 + stamp["nanosec"]
        if (event["seq"] != seq or event["object_id"] != BUTTON or event["action"] != action
                or event["state_before"] != previous or event["state_after"] != state
                or not 0 <= stamp["nanosec"] < 10**9 or ns < last_ns):
            raise ValueError("事件的对象、按放顺序、时间或灯态不符")
        previous, last_ns = state, ns
    states = {}
    for key, name, count, state in (
        ("before", "before", 0, initial),
        ("after_first_release", "after_1", 2, expected[1][1]),
        ("after_second_release", "after_2", 4, expected[3][1]),
    ):
        snap = read(name)
        measured = object_state(snap, BUTTON)["state"]
        if snap["episode_id"] != episode or measured != state or snap["events"] != events[:count]:
            raise ValueError("按前与两次松手快照未与同一回合的事件对应")
        states[key] = measured
    return {"ok": True, "episode_id": episode, "object_id": BUTTON, "seed": seed,
            **states, "events": events, "evidence_dir": str(directory)}


def press_btn05_twice(seed):
    if type(seed) is not int or not 0 <= seed <= 2**53 - 1:
        raise ValueError("seed 需要 0 至 9007199254740991 的整数")
    status = get_json("/sim/status")
    if status != {"safety": "NORMAL", "error": ""}:
        raise RuntimeError("工位当前状态 " + json.dumps(status, ensure_ascii=False))
    desc = get_json("/sim/interfaces.json")
    if desc["http"] != {"host": "10.10.10.9", "port": PORT} or "cab_01" not in desc["cabinet_geometry"]:
        raise RuntimeError("当前接口清单与礼嘉工位不匹配")
    if desc["ros_domain_id"] != DOMAIN:
        raise ValueError("仿真实例的 ROS 域与所选工位不一致")
    client = Path(__file__).with_name("btn05.pyz").resolve(strict=True)
    profile = control_profile(desc)
    runs = Path("runs").resolve()
    runs.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix="btn05-", dir=runs))
    try:
        (folder / "ros2.xml").write_bytes(profile)
        (folder / "interfaces.json").write_text(json.dumps(desc), encoding="utf-8")
        env = os.environ.copy()
        for key in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "PYTHONOPTIMIZE"):
            env.pop(key, None)
        env.update(ROS_DOMAIN_ID=str(desc["ros_domain_id"]), ROS_LOCALHOST_ONLY="0",
                   RMW_IMPLEMENTATION=desc["ros2"]["rmw"],
                   FASTRTPS_DEFAULT_PROFILES_FILE=str(folder / "ros2.xml"),
                   NO_PROXY="10.10.10.9,localhost,127.0.0.1", no_proxy="10.10.10.9,localhost,127.0.0.1")
        proof = folder / "proof"
        cmd = ["bash", "-c", 'source /opt/ros/humble/setup.bash && exec "$@"', "lijia-ros",
               "/usr/bin/python3", "-u", str(client), "--interfaces", str(folder / "interfaces.json"),
               "--output", str(proof), "--url", BASE, "--device-id", "cab_01",
               "--seed", str(seed), "--continuous-press"]
        with (folder / "client.log").open("w", encoding="utf-8") as log:
            completed = subprocess.run(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, check=False)
        if completed.returncode:
            lines = (folder / "client.log").read_text(encoding="utf-8", errors="replace").splitlines()
            detail = lines[-1][:400] if lines else f"退出码 {completed.returncode}"
            return {"ok": False, "error": detail, "evidence_dir": str(folder)}
        return load_proof(proof, seed)
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
        return {"ok": False, "error": str(exc), "evidence_dir": str(folder)}


def invoke(name, args):
    if not isinstance(args, dict):
        raise ValueError("参数应为 JSON 对象")
    if name == "get_d3_pose" and not args:
        return get_d3_pose()
    if name == "press_btn05_twice" and set(args) == {"seed"}:
        return press_btn05_twice(args["seed"])
    raise ValueError("可用调用是 get_d3_pose {} 和 press_btn05_twice {\"seed\":42}")


if __name__ == "__main__":
    try:
        if len(sys.argv) != 3:
            raise ValueError("用法为 agent_tools.py 工具名 'JSON参数'")
        result = invoke(sys.argv[1], json.loads(sys.argv[2]))
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as exc:
        result = {"ok": False, "error": str(exc) or type(exc).__name__}
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    sys.exit(0 if result["ok"] else 1)
