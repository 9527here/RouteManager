"""H012 原动力柜外部评测服务。一个进程独占一个物理世界、ROS 域和 HTTP 地址。"""

import argparse
import faulthandler
import json
import math
import os
import queue
import signal
import sys
import tempfile
import time
import traceback
import uuid
from ipaddress import IPv4Address
from pathlib import Path

from power_eval.protocol import ROOT, atomic_json, digest

from .contract import GROUPS, layout, lidar_profile
from .http_api import Api


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--layout", type=Path, default=Path(__file__).with_name("original_cabinet.json")
    )
    parser.add_argument(
        "--scene",
        type=Path,
        default=ROOT / "outputs/factory_nav_power/power_cabinet.usda",
    )
    parser.add_argument(
        "--lidar-config",
        type=Path,
        default=Path(__file__).with_name("lidar_reference.json"),
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--lan-address", type=IPv4Address, help="额外监听的内网 IPv4 地址")
    parser.add_argument("--ros-tcp-port", type=int, default=18775)
    parser.add_argument("--asset-package", type=Path, help="随内网接口交付的场景 ZIP")
    parser.add_argument(
        "--gui", action="store_true", help="显示接收外部指令的 Isaac Sim 窗口"
    )
    parser.add_argument(
        "--no-robot-cameras",
        action="store_true",
        help="GUI 观看模式，停用七路机载 RGB 及其深度产品",
    )
    parser.add_argument("--port", type=int, default=18771)
    parser.add_argument(
        "--domain", type=int, default=int(os.environ.get("ROS_DOMAIN_ID", "174"))
    )
    parser.add_argument("--output", type=Path, help="本次部署的新目录")
    for name, default in (("joint", 30), ("camera", 10), ("lidar", 10)):
        parser.add_argument(f"--{name}-hz", type=float, default=default)
    for group in GROUPS:
        parser.add_argument(
            f"--{group}-timeout",
            type=float,
            default=0.5 if group in ("head", "chassis", "lift") else 3.0,
        )
    args = parser.parse_args()
    if args.no_robot_cameras and not args.gui:
        parser.error("机载相机关闭选项仅用于 GUI 观看模式")
    cfg = layout(json.loads(args.layout.read_text()))
    scan = lidar_profile(json.loads(args.lidar_config.read_text()))
    if not 0 <= args.domain <= 232:
        parser.error("ROS 域超出 0..232")
    if args.lan_address and (args.lan_address.is_unspecified or args.lan_address.is_multicast):
        parser.error("内网地址必须是客户端可连接的服务器单播地址")
    if args.lan_address and (not 1 <= args.ros_tcp_port <= 65535 or args.port == args.ros_tcp_port):
        parser.error("请给 HTTP 和 ROS TCP 选择不同的有效端口")
    rates = {"joint": args.joint_hz, "camera": args.camera_hz, "lidar": args.lidar_hz}
    if not all(math.isfinite(v) and 0 < v <= 240 for v in rates.values()):
        parser.error("采样频率必须在 (0,240] 内")
    timeouts = {g: getattr(args, g + "_timeout") for g in GROUPS}
    if not all(math.isfinite(v) and v > 0 for v in timeouts.values()):
        parser.error("断流时限必须为正数")
    os.environ["ROS_DOMAIN_ID"] = str(args.domain)
    if args.output:
        out = args.output.resolve()
        out.mkdir(parents=True, exist_ok=False)
    else:
        base = ROOT / "outputs/unified_sim"
        base.mkdir(exist_ok=True)
        out = Path(tempfile.mkdtemp(prefix=f"domain{args.domain}-", dir=base)).resolve()
    viewer_id = {"id": uuid.uuid4().hex, "pid": os.getpid()} if args.gui else None
    lan_address = str(args.lan_address) if args.lan_address else None
    downloads = {}
    if lan_address:
        from .lan import delivery_files, public_manifest, write_profiles

        write_profiles(out, lan_address, args.ros_tcp_port)
        os.environ["ROS_LOCALHOST_ONLY"] = "0"
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(out / "ros2-server.xml")
        downloads = delivery_files(out, args.layout, args.scene, args.asset_package)
    api = Api(args.host, args.port, viewer=viewer_id, lan_address=lan_address, downloads=downloads)
    print(
        f"实例目录 {out}，HTTP {args.host}:{args.port}，ROS 域 {args.domain}",
        flush=True,
    )
    app = world = sensors = bridge = viewport = None
    signals = {"stop": False, "operator": None, "pause": False}

    def handle(signum, frame):
        if signum in (signal.SIGTERM, signal.SIGINT):
            signals["stop"] = True
        elif signum in (signal.SIGTSTP, signal.SIGCONT):
            signals["pause"] = signum == signal.SIGTSTP
        else:
            signals["operator"] = signum

    for sig in (
        signal.SIGTERM,
        signal.SIGINT,
        signal.SIGUSR1,
        signal.SIGUSR2,
        signal.SIGTSTP,
        signal.SIGCONT,
    ):
        signal.signal(sig, handle)
    try:
        from isaacsim import SimulationApp

        app = SimulationApp(
            {
                "headless": not args.gui,
                "hide_ui": not args.gui,
                "width": 1280,
                "height": 720,
                "disable_viewport_updates": not args.gui,
                "renderer": "RayTracedLighting",
                "extra_args": [
                    *(["--enable", "omni.kit.window.title"] if args.gui else []),
                    "--/exts/isaacsim.physics.newton/auto_switch_on_startup=false",
                    "--/exts/isaacsim.core.simulation_manager/default_engine=physx",
                    "--/app/hydraEngine/waitIdle=" + ("false" if args.gui else "true"),
                    "--/app/renderer/waitIdle=" + ("false" if args.gui else "true"),
                ],
            }
        )
        sys.path.insert(0, os.environ["H012_ROS_BINDINGS"])
        from power_eval.factory.trial import FactoryWorld

        from .episode import Episode
        from .frames import Frames, as_pose
        from .layout import build
        from .ros import Bridge
        from .sensors import Sensors

        paths, grid, initial = build(cfg, out, args.scene)
        world = FactoryWorld(app, out / "scene.usda", initial)
        world.grip_model = json.loads(
            world.root.GetAttribute("routeManager:gripperStrokeModelJson").Get()
        )
        episode = Episode(world, cfg, paths, grid, out)
        frames = Frames(world, scan)
        bridge = Bridge(world, timeouts)
        if args.gui:
            from .viewport import DemoViewport

            viewport = DemoViewport(
                world, episode, out, api.feed, fast_view=args.no_robot_cameras
            )
            # 先让原生视口完成第一帧，再为七路传感器分配渲染产品。
            for _ in range(3):
                app.update()
        deployment = json.loads((out / "scene.json").read_text())
        survey = deployment.get("survey_navigation")
        depth_geometry = None
        if survey:
            depth_geometry = (
                Path(deployment["source"]).parent / survey["metric_surfaces"]
            )
            if digest(depth_geometry) != survey["metric_surface_sha256"]:
                raise ValueError("实扫深度的度量几何与场景版本不符")
        sensors = Sensors(
            world,
            frames,
            bridge,
            scan,
            cameras_enabled=not args.no_robot_cameras,
            depth_geometry=depth_geometry,
        )
        description = {
            "layout": cfg,
            "scene_source": deployment["source"],
            "device_geometry": deployment["cabinet_geometry"],
            "depth_source": "RTX 可见物体与同光心实扫静态几何的最近光轴 Z"
            if survey
            else "RTX 光轴 Z",
            **(
                {"original_nurec_sha256": survey["full_nurec_sha256"]} if survey else {}
            ),
            "robot_layers": {
                spec.layer.realPath: digest(spec.layer.realPath)
                for spec in world.root.GetPrimStack()
                if spec.layer.realPath
                and Path(spec.layer.realPath).name == "humanoid_robot.usd"
            },
            "qos": {
                "command": "RELIABLE/KEEP_LAST/1",
                "joint_and_sensor": "BEST_EFFORT/KEEP_LAST/5",
                "tf_static": "RELIABLE/TRANSIENT_LOCAL/KEEP_LAST/1",
            },
            "ground_reference": "水平工厂支撑面 z=0，位于底盘正下方，X 保持车头水平方向。",
            "clock": "物理仿真时钟。单实例跨重置连续，记录的 sec 和 nanosec 均来自当前物理步。",
            "frequency_sim_hz": {
                **rates,
                "camera": rates["camera"] if sensors.cameras_enabled else 0,
            },
            "camera_streams": "continuous" if sensors.cameras_enabled else "off",
            "watchdog_wall_seconds": timeouts,
            "ros_domain_id": args.domain,
            "http": {"host": args.host, "port": args.port},
            "map": "map.yaml",
            "cabinet_geometry": episode.geometry,
            "supported_states": {"btn_05": {"lit": "bool", "pressed": "bool"}},
            "reset_overrides": {"btn_05": {"lit": [False, True]}},
            "actions": ["press", "release"],
            "starts": episode.origins,
            "default_joint_positions": dict(
                zip(world.names, world.targets[0].tolist())
            ),
            "joint_limits": {
                n: [float(x) if math.isfinite(x) else None for x in v]
                for n, v in bridge.bounds.items()
            },
            "max_joint_velocities": {n: float(s) for n, s in bridge.speeds.items()},
            "wheel_modules": world.drive.cfg["modules"],
            "home_bounds_base_m": episode.footprint,
            "cameras": sensors.calibration,
            "lidars": sensors.scan,
            "fixed_tf": {
                c: {"parent": p, **as_pose(m)} for c, (p, m) in frames.fixed.items()
            },
            "right_arm_joint_frames": [
                [n, p.tolist(), a.tolist()] for n, p, a in world.kin.joint_frames
            ],
            "right_pad_collision_points": episode.pad_clouds,
            "gripper": world.grip_model,
        }
        if viewer_id:
            description["viewer"] = viewer_id
        atomic_json(out / "interfaces.json", description)
        if lan_address:
            atomic_json(out / "interfaces-lan.json", public_manifest(
                description, lan_address, args.ros_tcp_port, downloads, args.scene
            ))
        periods = {n: round(1e9 / hz) for n, hz in rates.items()}
        due = {}

        def publish(warm=False):
            ns = episode.physical_ns()
            t = bridge.publish_clock(ns)
            sampled = {n: warm or ns >= due[n] for n in rates}
            if sampled["joint"]:
                bridge.joint_feedback(t)
            if any(sampled.values()):
                frames.publish(bridge, t, static=warm)
            if sampled["camera"] and sensors.cameras_enabled:
                started = time.perf_counter()
                sensors.images(t, warm=warm)
                if viewport:
                    viewport.sections["robot_cameras"] += time.perf_counter() - started
            if sampled["lidar"]:
                started = time.perf_counter()
                sensors.lidar(t)
                if viewport:
                    viewport.sections["lidar"] += time.perf_counter() - started
            for n, yes in sampled.items():
                if yes:
                    due[n] = ns + periods[n] if warm else due[n] + periods[n]

        def reset(plan):
            api.unavailable("仿真正在重置")
            bridge.fence(episode.physical_ns(), False)
            result = episode.reset(plan)
            publish(warm=True)
            bridge.fence(episode.physical_ns(), True)
            api.publish(episode.snapshot(), episode.safety, "")
            return result

        if args.gui:
            faulthandler.dump_traceback_later(60, file=sys.__stderr__)
        try:
            reset(episode.plan({"seed": 42} if args.gui else {}))
        finally:
            if args.gui:
                faulthandler.cancel_dump_traceback_later()
        print("统一仿真接口就绪", flush=True)
        faulted = False

        def fault(exc):
            traceback.print_exc()
            episode.safety, episode.error = "LOCKED", str(exc)
            bridge.fence(bridge.now_ns, False)
            api.fault(str(exc))

        while not signals["stop"] and app.is_running():
            if viewport:
                started = time.perf_counter()
                viewport.update(paused=signals["pause"], faulted=faulted)
                viewport.sections["viewport_and_preview"] += (
                    time.perf_counter() - started
                )
                if not faulted:
                    viewport.stats()
                if not app.is_running():
                    break
            try:
                future, data = api.requests.get_nowait()
            except queue.Empty:
                future = None
            if future is not None:
                try:
                    plan = episode.plan(data)
                except ValueError as exc:
                    future.set_result((400, {"error": str(exc)}))
                else:
                    if episode.safety == "ESTOP_TRIPPED":
                        future.set_result((503, {"error": "本实例急停尚未解除"}))
                    else:
                        try:
                            result = reset(plan)
                            faulted = False
                            future.set_result((200, result))
                        except Exception as exc:  # noqa: BLE001 -- HTTP 边界必须返回 500 并冻结该实例。
                            fault(exc)
                            faulted = True
                            future.set_result((500, {"error": str(exc)}))
            if faulted:
                time.sleep(0.01)
                continue
            op = signals["operator"]
            signals["operator"] = None
            if op == signal.SIGUSR1:
                episode.stop_motion()
                episode.safety, episode.error = "ESTOP_TRIPPED", "实例已急停"
                bridge.fence(episode.physical_ns(), False)
            elif op == signal.SIGUSR2 and episode.safety == "ESTOP_TRIPPED":
                episode.safety, episode.error = "NORMAL", ""
                bridge.fence(episode.physical_ns(), True)
            try:
                error = bridge.apply() if episode.safety == "NORMAL" else episode.error
                if signals["pause"]:
                    time.sleep(0.01)
                else:
                    previous = episode.safety
                    started = time.perf_counter()
                    episode.step()
                    if viewport:
                        viewport.sections["physics_and_contact"] += (
                            time.perf_counter() - started
                        )
                    if previous != episode.safety:
                        bridge.fence(episode.physical_ns(), False)
                    publish()
                api.publish(episode.snapshot(), episode.safety, episode.error or error)
            except Exception as exc:  # noqa: BLE001 -- 物理或渲染失效后暂停，等待显式重置。
                fault(exc)
                faulted = True
    except Exception as exc:
        traceback.print_exc()
        api.unavailable(str(exc))
        raise
    finally:
        api.close()
        if bridge:
            bridge.close()
        if sensors:
            sensors.close()
        if world:
            world.close()
        if app:
            app.close()


if __name__ == "__main__":
    main()
