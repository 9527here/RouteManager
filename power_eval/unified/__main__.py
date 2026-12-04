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
from copy import copy
from io import BytesIO
from ipaddress import IPv4Address
from pathlib import Path

from power_eval.protocol import PHYSICS_HZ, ROOT, atomic_json, digest

from .camera_delivery import CameraDelivery
from .contract import GROUPS, ROLES, layout, lidar_profile, stamp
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
    parser.add_argument("--observer-port", type=int, help="浏览器打开 HTTP 根路径时跳转的旁观端口")
    parser.add_argument("--asset-package", type=Path, help="随内网接口交付的场景 ZIP")
    parser.add_argument(
        "--gui", action="store_true", help="显示接收外部指令的 Isaac Sim 窗口"
    )
    parser.add_argument(
        "--no-robot-cameras",
        action="store_true",
        help="GUI 观看模式，停用七路机载 RGB 及其深度产品",
    )
    parser.add_argument(
        "--wrist-720p", action="store_true",
        help="腕部原生 1280×720；与 --right-wrist-1080p 同用时左腕输出 960×720",
    )
    parser.add_argument(
        "--all-cameras-1080p", action="store_true",
        help="七路机载相机按原宽高比原生渲染至 1080 行，等比换算各镜头标定",
    )
    right_wrist = parser.add_mutually_exclusive_group()
    right_wrist.add_argument(
        "--right-wrist-2x480", action="store_true",
        help="右腕原生渲染 1708×960，网页和 ROS 输出 854×480",
    )
    right_wrist.add_argument(
        "--right-wrist-1080p", action="store_true",
        help="右腕原生渲染并输出 1440×1080，更新对应的 ROS 相机内参",
    )
    parser.add_argument("--port", type=int, default=18771)
    parser.add_argument("--camera-policy", choices=("continuous", "on-demand"),
                        default="continuous", help="机载相机持续采样，或按已匹配的 ROS 图像订阅采样")
    parser.add_argument(
        "--reuse-resident-cameras", action="store_true",
        help="按需模式下，已经预热且仍驻留的相机重连时跳过重复预热",
    )
    parser.add_argument(
        "--prewarm-cameras", nargs="+", choices=tuple(ROLES.values()), default=(),
        help="启动就绪前一次性预热指定机位，运行期间仍按需渲染",
    )
    parser.add_argument(
        "--camera-render-worker", action="store_true",
        help="将按需机载相机放在独立渲染进程，由物理线程提供曝光快照",
    )
    parser.add_argument(
        "--camera-render-duty", type=float, default=0.5,
        help="按需模式为同步采图分配的墙钟时间比例，1 表示不预留物理推进时间",
    )
    parser.add_argument(
        "--observation-on-demand", action="store_true",
        help="仅在有 ROS 订阅者时生成动态 TF 和雷达点云",
    )
    parser.add_argument(
        "--robot-local-tf", action="store_true",
        help="发布以 base_link 为根的可靠动态 TF，底盘世界位姿通过评测接口查询",
    )
    parser.add_argument(
        "--domain", type=int, default=int(os.environ.get("ROS_DOMAIN_ID", "174"))
    )
    parser.add_argument("--output", type=Path, help="本次部署的新目录")
    parser.add_argument("--physics-hz", type=int, choices=(60, 120, PHYSICS_HZ),
                        default=PHYSICS_HZ, help="物理步频，低步频用于单独对照")
    for name, default in (("joint", 30), ("camera", 10), ("lidar", 10)):
        parser.add_argument(f"--{name}-hz", type=float, default=default)
    for group in GROUPS:
        parser.add_argument(
            f"--{group}-timeout",
            type=float,
            default=0.5 if group in ("head", "chassis", "lift") else 3.0,
        )
    parser.add_argument(
        "--rgbd-mode", choices=("individual", "tiled-rgbd", "grouped-readback"), default="individual",
        help="胸前和双腕 RGB-D 的渲染与读回方式",
    )
    args = parser.parse_args()
    wrist_override = args.wrist_720p or args.right_wrist_2x480 or args.right_wrist_1080p
    if args.all_cameras_1080p and wrist_override:
        parser.error("全机位和单独腕部分辨率不能同时指定")
    wrist_preview_enabled = args.all_cameras_1080p or wrist_override
    if wrist_preview_enabled and (args.no_robot_cameras or args.rgbd_mode != "individual"):
        parser.error("相机分辨率选项需要启用独立的机载相机产品")
    if args.no_robot_cameras and not args.gui:
        parser.error("机载相机关闭选项仅用于 GUI 观看模式")
    if args.camera_policy == "on-demand" and (args.no_robot_cameras or args.rgbd_mode != "individual"):
        parser.error("按需渲染需要启用独立的机载相机产品")
    if args.reuse_resident_cameras and args.camera_policy != "on-demand":
        parser.error("复用已预热相机需要按需渲染")
    if args.prewarm_cameras and args.camera_policy != "on-demand":
        parser.error("启动预热选项需要按需渲染")
    if args.camera_render_worker and (args.camera_policy != "on-demand" or args.prewarm_cameras):
        parser.error("独立相机需要按需渲染，首次渲染由订阅触发")
    if not 0 < args.camera_render_duty <= 1:
        parser.error("相机渲染时间比例必须在 (0, 1] 内")
    cfg = layout(json.loads(args.layout.read_text()))
    scan = lidar_profile(json.loads(args.lidar_config.read_text()))
    if not 0 <= args.domain <= 232:
        parser.error("ROS 域超出 0..232")
    if args.lan_address and (args.lan_address.is_unspecified or args.lan_address.is_multicast):
        parser.error("内网地址必须是客户端可连接的服务器单播地址")
    if args.lan_address and (not 1 <= args.ros_tcp_port <= 65535 or args.port == args.ros_tcp_port):
        parser.error("请给 HTTP 和 ROS TCP 选择不同的有效端口")
    if args.observer_port is not None and (
        not args.lan_address or not 1 <= args.observer_port <= 65535
        or args.observer_port in (args.port, args.ros_tcp_port)
    ):
        parser.error("旁观跳转需要内网地址和独立的有效端口")
    rates = {"joint": args.joint_hz, "camera": args.camera_hz, "lidar": args.lidar_hz}
    if not all(math.isfinite(v) and 0 < v <= args.physics_hz for v in rates.values()):
        parser.error("采样频率必须为正且不超过物理步频")
    timeouts = {g: getattr(args, g + "_timeout") for g in GROUPS}
    if not all(math.isfinite(v) and v > 0 for v in timeouts.values()):
        parser.error("断流时限必须为正数")
    os.environ["ROS_DOMAIN_ID"] = str(args.domain)
    if args.output:
        out = args.output.resolve()
        out.mkdir(parents=True, exist_ok=False)
    else:
        base = ROOT / "outputs/unified_sim"
        base.mkdir(parents=True, exist_ok=True)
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
    api = Api(args.host, args.port, viewer=viewer_id, lan_address=lan_address, downloads=downloads,
              wrist_view=wrist_preview_enabled and args.gui,
              observer_url=f"http://{lan_address}:{args.observer_port}/" if args.observer_port else None)
    print(
        f"实例目录 {out}，HTTP {args.host}:{args.port}，ROS 域 {args.domain}",
        flush=True,
    )
    app = world = sensors = bridge = viewport = delivery = camera_worker = None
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
        from .ros import Bridge, FEEDBACK, JointState
        from .sensors import Sensors, pack_image
        from builtin_interfaces.msg import Time
        from std_msgs.msg import Header

        paths, grid, initial = build(cfg, out, args.scene)
        world = FactoryWorld(app, out / "scene.usda", initial, physics_hz=args.physics_hz)
        if not math.isclose(world.sim.get_physics_dt(), 1 / args.physics_hz, rel_tol=1e-6):
            raise RuntimeError("PhysX 实际步长与所选频率不一致")
        world.grip_model = json.loads(
            world.root.GetAttribute("routeManager:gripperStrokeModelJson").Get()
        )
        episode = Episode(world, cfg, paths, grid, out)
        frames = Frames(world, scan, robot_local_tf=args.robot_local_tf)
        bridge = Bridge(world, timeouts, physics_dt=world.sim.get_physics_dt(), robot_local_tf=args.robot_local_tf)
        cabinet_joints = None
        if episode.d3:
            cabinet_joints = bridge.node.create_publisher(JointState, episode.d3.catalog["joint_topic"], FEEDBACK)
        if args.gui:
            from .viewport import DemoViewport

            viewport = DemoViewport(
                world, episode, out, api.feed, fast_view=args.no_robot_cameras,
                on_demand=args.camera_policy == "on-demand",
            )
            # 先让原生视口完成第一帧，再为七路传感器分配渲染产品。
            for _ in range(3):
                app.update()
        deployment = json.loads((out / "scene.json").read_text())
        survey = deployment.get("survey_navigation")
        depth_geometry = None
        if survey and "metric_surfaces" in survey:
            depth_geometry = (
                Path(deployment["source"]).parent / survey["metric_surfaces"]
            )
            if digest(depth_geometry) != survey["metric_surface_sha256"]:
                raise ValueError("实扫深度的度量几何与场景版本不符")
        camera_options = dict(
            depth_geometry=depth_geometry,
            rgbd_mode=args.rgbd_mode,
            wrist_720p=args.wrist_720p,
            right_wrist_2x480=args.right_wrist_2x480,
            right_wrist_1080p=args.right_wrist_1080p,
            all_cameras_1080p=args.all_cameras_1080p,
        )
        sensors = Sensors(
            world, frames, bridge, scan, cameras_enabled=not args.no_robot_cameras,
            camera_policy=args.camera_policy,
            reuse_resident_cameras=args.reuse_resident_cameras or bool(args.prewarm_cameras),
            external_render=args.camera_render_worker, **camera_options,
        )
        if args.camera_render_worker:
            from .camera_process import CameraProcess, CameraSnapshot

            snapshot_source = CameraSnapshot(world, episode, sensors, paths)
            camera_worker = CameraProcess({
                "scene": str(out / "scene.usda"),
                "camera_paths": {role: str(prim.GetPath()) for role, prim in frames.cameras.items()},
                "sensor_options": camera_options,
                "disable_prims": snapshot_source.disable_prims,
            })
            if camera_worker.calibration != sensors.calibration:
                raise RuntimeError("独立相机的分辨率或标定与 ROS 接口不一致")
        description = {
            "layout": cfg,
            **({"interaction_device": {k: v for k, v in episode.d3.catalog.items() if k != "operators"}}
               if episode.d3 else {}),
            "scene_source": deployment["source"],
            "device_geometry": deployment["cabinet_geometry"],
            "depth_source": "RTX 可见物体与同光心实扫静态几何的最近光轴 Z"
            if depth_geometry is not None
            else "RTX 光轴 Z",
            **(
                {"original_nurec_sha256": survey["full_nurec_sha256"]}
                if survey and "full_nurec_sha256" in survey else {}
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
                **({"tf": "RELIABLE/VOLATILE/KEEP_LAST/5"} if args.robot_local_tf else {}),
                "tf_static": "RELIABLE/TRANSIENT_LOCAL/KEEP_LAST/1",
            },
            **({"tf_root": "base_link"} if args.robot_local_tf else {}),
            "ground_reference": "水平工厂支撑面 z=0，位于底盘正下方，X 保持车头水平方向。",
            "clock": "物理仿真时钟。单实例跨重置连续，记录的 sec 和 nanosec 均来自当前物理步。",
            "frequency_sim_hz": {
                **rates,
                "camera": rates["camera"] if sensors.cameras_enabled else 0,
            },
            "camera_streams": sensors.camera_policy,
            "physics_hz": args.physics_hz,
            "camera_rendering": {
                "products": len(sensors.cameras) if camera_worker is not None else len(sensors.products),
                "tiled_rgbd_roles": list(sensors.rgbd_batch.roles) if args.rgbd_mode == "tiled-rgbd" else [],
                "grouped_readback_roles": list(sensors.rgbd_batch.roles) if sensors.rgbd_batch else [],
                **({"wall_time_duty": args.camera_render_duty}
                   if sensors.camera_policy == "on-demand" and camera_worker is None else {}),
                **({"startup_prewarm_roles": list(dict.fromkeys(args.prewarm_cameras))} if args.prewarm_cameras else {}),
                **({"worker_process": True} if camera_worker is not None else {}),
            },
            "lift_reference_limits": {
                "speed_mps": bridge.lift_limits.speed,
                "acceleration_mps2": bridge.lift_limits.acceleration,
                "deceleration_mps2": bridge.lift_limits.deceleration,
                "basis": "仿真试用，待真机配置核对",
            },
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
        wrist_frame = 0
        camera_ready_at = 0.0
        camera_recovery_ratio = 1 / args.camera_render_duty - 1

        def encode_wrist(pixels, meta):
            from PIL import Image

            jpeg = BytesIO()
            Image.fromarray(pixels).save(jpeg, format="JPEG", quality=90, subsampling=0)
            return jpeg.getvalue(), {**meta, "size": [pixels.shape[1], pixels.shape[0]]}

        def wrist_meta(t):
            return {"stamp": {"sec": t.sec, "nanosec": t.nanosec},
                    "episode_id": episode.id, "view": "right_wrist"}

        def send_wrist(jpeg, meta):
            nonlocal wrist_frame
            wrist_frame += 1
            api.wrist_feed.publish(jpeg, {**meta, "frame": wrist_frame})

        def publish_wrist(t, pixels):
            if api.wrist_feed.readers:
                send_wrist(*encode_wrist(pixels, wrist_meta(t)))

        def prepare_delivery(_stamp, frames, pixels, meta):
            messages = []
            for header, outputs, info_pub, info in frames:
                messages.extend((pub, pack_image(header, image, encoding))
                                for pub, image, encoding in outputs)
                messages.append((info_pub, info))
            wrist = encode_wrist(pixels, meta) if pixels is not None and api.wrist_feed.readers else None

            def send():
                for publisher, message in messages:
                    publisher.publish(message)
                if wrist is not None:
                    send_wrist(*wrist)

            return send

        def queue_delivery(t, frames, pixels):
            delivery.submit(t, frames, pixels, wrist_meta(t) if pixels is not None else None)

        if sensors.camera_policy == "on-demand":
            delivery = CameraDelivery(prepare_delivery)

        def collect_worker_image(t, capture):
            result, error = camera_worker.poll()
            if error:
                sensors.last_capture_issue = error
                return
            view = bool(api.wrist_feed and api.wrist_feed.readers)
            requested = {}
            for role, (_, outputs, info, info_pub) in sensors.cameras.items():
                channels = tuple(name for name, (_, pub) in outputs.items() if pub.get_subscription_count())
                if channels:
                    requested[role] = channels
                elif info_pub.get_subscription_count():
                    copy_info = copy(info)
                    copy_info.header = Header(stamp=t, frame_id=role + "_optical")
                    info_pub.publish(copy_info)
            render_channels = requested.copy()
            if view and "rgb" not in render_channels.get("right_wrist", ()):
                render_channels["right_wrist"] = (*render_channels.get("right_wrist", ()), "rgb")
            sensors.active_roles = set(render_channels)
            if result:
                captured_channels, metadata, response = result
                view_at_capture, episode_id = metadata
                sensors.render_steps = response["render_steps"]
                sensors.rendered_by_role = response["native_frames_by_role"]
                sensors.last_render_wait_s = response["render_wait_s"]
                sensors.max_render_wait_s = max(sensors.max_render_wait_s, sensors.last_render_wait_s)
                sensors.last_capture_issue = response.get("issue")
                if response["status"] == "unready":
                    sensors.skipped_samples += 1
                elif captured_channels == render_channels and episode.id == episode_id:
                    exposure = Time(**stamp(response["stamp_ns"]))
                    groups = []
                    for role, channels in requested.items():
                        _, outputs, info, info_pub = sensors.cameras[role]
                        header = Header(stamp=exposure, frame_id=role + "_optical")
                        copy_info = copy(info)
                        copy_info.header = header
                        frames_out = tuple((outputs[name][1], response["images"][role][name],
                                            "rgb8" if name == "rgb" else "32FC1") for name in channels)
                        groups.append((header, frames_out, info_pub, copy_info))
                    wrist = response["images"]["right_wrist"]["rgb"] if view_at_capture and view else None
                    if groups or wrist is not None:
                        delivery.submit(exposure, groups, wrist, wrist_meta(exposure) if wrist is not None else None)
            if capture and render_channels and camera_worker.available():
                job = snapshot_source.freeze(t.sec * 1_000_000_000 + t.nanosec, render_channels)
                job["episode_id"] = episode.id
                camera_worker.submit(job, (view, episode.id))

        def prepare_sample_viewport():
            # 采样会在同一物理步泵 Kit。旁观页在此排队读回，不额外触发机载渲染。
            started = time.perf_counter()
            viewport.update(shared_render=True)
            viewport.sections["viewport_and_preview"] += time.perf_counter() - started

        def publish(warm=False, startup_prewarmed=False):
            nonlocal camera_ready_at
            ns = episode.physical_ns()
            t = bridge.publish_clock(ns)
            sampled = {n: warm or ns >= due[n] for n in rates}
            drops = 0
            capture = sampled["camera"]
            if delivery is not None:
                completed, drops, delivery_error = delivery.poll()
                if delivery_error is not None:
                    raise RuntimeError("相机后台发布失败") from delivery_error
                for capture_stamp, roles in completed:
                    sensors.record_delivery(capture_stamp, roles)
                # 额定相机频率低于关节频率时等下一个关节采样点，再统一发布真实曝光戳。
                if rates["camera"] <= rates["joint"] and not sampled["joint"]:
                    sampled["camera"] = capture = False
                capture = capture and time.perf_counter() >= camera_ready_at
            if sampled["joint"] or (capture and delivery is not None):
                bridge.joint_feedback(t)
            if cabinet_joints is not None and (sampled["joint"] or sampled["camera"]):
                episode.d3.publish_joints(cabinet_joints, t)
            if any(sampled.values()):
                frames.publish(bridge, t, static=warm, only_subscribed=args.observation_on_demand)
            if sampled["camera"]:
                if camera_worker is not None:
                    collect_worker_image(t, capture)
                elif sensors.cameras_enabled and capture and not startup_prewarmed:
                    started = time.perf_counter()
                    steps_before = sensors.render_steps
                    preview_before = viewport.sections["viewport_and_preview"] if viewport else 0
                    wrist_preview = publish_wrist if api.wrist_feed and api.wrist_feed.readers else None
                    sensors.images(t, warm=warm,
                                   before_render=prepare_sample_viewport if viewport else None,
                                   preview=wrist_preview,
                                   submit=queue_delivery if delivery is not None else None)
                    finished = time.perf_counter()
                    if delivery is not None and sensors.render_steps != steps_before:
                        camera_ready_at = finished + (finished - started) * camera_recovery_ratio
                    if viewport:
                        preview_time = viewport.sections["viewport_and_preview"] - preview_before
                        viewport.sections["robot_cameras"] += finished - started - preview_time
                state = sensors.camera_state(ns)
                if delivery is not None:
                    state["overwritten_exposures"] = drops
                if camera_worker is not None:
                    state["worker_process"] = True
                api.update_camera_state(state)
            if sampled["lidar"]:
                started = time.perf_counter()
                sensors.lidar(t, only_subscribed=args.observation_on_demand)
                if viewport:
                    viewport.sections["lidar"] += time.perf_counter() - started
            for n, yes in sampled.items():
                if yes:
                    if warm:
                        due[n] = ns + periods[n]
                    elif n == "camera" and delivery is not None:
                        due[n] += (1 + (ns - due[n]) // periods[n]) * periods[n]
                    else:
                        due[n] += periods[n]

        def reset(plan, *, startup=False):
            nonlocal camera_ready_at
            api.unavailable("仿真正在重置")
            if delivery is not None:
                delivery.reset()
                camera_ready_at = 0.0
            if camera_worker is not None:
                camera_worker.reset()
            bridge.fence(episode.physical_ns(), False)
            result = episode.reset(plan)
            startup_prewarmed = startup and bool(args.prewarm_cameras)
            if startup_prewarmed:
                started = time.perf_counter()
                sensors.prewarm(args.prewarm_cameras, Time(**stamp(episode.physical_ns())))
                print(f"启动相机预热完成：{', '.join(dict.fromkeys(args.prewarm_cameras))}，"
                      f"{time.perf_counter() - started:.3f} 秒", flush=True)
            publish(warm=True, startup_prewarmed=startup_prewarmed)
            bridge.fence(episode.physical_ns(), True)
            api.publish(episode.snapshot(), episode.safety, "")
            return result

        if args.gui:
            faulthandler.dump_traceback_later(60, file=sys.__stderr__)
        try:
            reset(episode.plan({"seed": 42} if args.gui else {}), startup=True)
        finally:
            if args.gui:
                faulthandler.cancel_dump_traceback_later()
        print("统一仿真接口就绪", flush=True)
        faulted = False

        def fault(exc):
            traceback.print_exc()
            if delivery is not None:
                delivery.reset()
            episode.safety, episode.error = "LOCKED", str(exc)
            bridge.fence(bridge.now_ns, False)
            api.fault(str(exc))

        while not signals["stop"] and app.is_running():
            if (signals["pause"] or faulted) and sensors.camera_policy == "on-demand" and sensors.active_roles:
                sensors.suspend_demand()
                api.update_camera_state(sensors.camera_state(episode.physical_ns()))
            if viewport:
                if camera_worker is not None or sensors.camera_policy != "on-demand" or not sensors.active_roles:
                    started = time.perf_counter()
                    viewport.update(paused=signals["pause"], faulted=faulted,
                                    before_independent_render=None if camera_worker is not None else sensors.suspend_demand)
                    viewport.sections["viewport_and_preview"] += time.perf_counter() - started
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
                error = bridge.apply(advance=not signals["pause"]) if episode.safety == "NORMAL" else episode.error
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
        if camera_worker is not None:
            camera_worker.close()
        if delivery:
            delivery.close()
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
