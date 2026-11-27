"""工厂导航及到柜操作评测入口。Kit 模块必须在 SimulationApp 启动后导入。"""

import argparse
import json
import math
import tempfile
import traceback
from datetime import datetime
from pathlib import Path

from power_eval.protocol import ROOT, atomic_json, digest


def main():
    parser = argparse.ArgumentParser(description="H012 工厂导航、地图和电柜状态评测")
    parser.add_argument("action", choices=["build", "run", "view"])
    parser.add_argument("--directory", type=Path, default=ROOT / "outputs/factory_nav_power")
    parser.add_argument(
        "--start", choices=["receiving", "inspection", "approach", "cabinet"], default="receiving"
    )
    parser.add_argument(
        "--goal", choices=["cabinet", "inspection", "approach", "receiving"], default="cabinet"
    )
    parser.add_argument("--policy", choices=["reference", "hold"], default="reference")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--no-images", action="store_true", help="仅记录导航、接触和机构数值")
    args = parser.parse_args()
    folder = args.directory.resolve()
    from isaacsim import SimulationApp

    gui = args.gui or args.action == "view"
    app = SimulationApp(
        {
            "headless": not gui,
            "hide_ui": not gui,
            "disable_viewport_updates": not gui,
            "extra_args": [
                "--/exts/isaacsim.core.simulation_manager/default_engine=physx",
                "--/exts/isaacsim.physics.newton/auto_switch_on_startup=false",
            ],
        }
    )
    exit_code = 0
    try:
        from .grid import Grid, check_landmarks, render_map, write_map
        from .report import write_index, write_report
        from .scene import FLOOR, MAP_BOUNDS, ROBOT_PRIM, build

        if args.action == "build":
            if folder.exists():
                raise FileExistsError(f"交付目录已存在：{folder}；可直接 run 或指定新的 --directory")
            folder.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=folder.parent) as tmp:
                stage = build(Path(tmp))
                from .indicator import author_layer

                stage = author_layer(Path(tmp))
                grid = write_map(stage, Path(tmp), MAP_BOUNDS, ROBOT_PRIM, FLOOR, (0.015, 2.2))
                meta = json.loads((Path(tmp) / "scene.json").read_text())
                render_map(grid, Path(tmp) / "map_overview.png", meta["goals"], [])
                write_index(Path(tmp))
                stage = None
                Path(tmp).rename(folder)
            return
        metadata = json.loads((folder / "scene.json").read_text())
        if digest(folder / metadata["scene"]) != metadata["scene_sha256"]:
            raise ValueError("场景文件已修改，请从同版场景重新生成栅格")
        if (
            metadata.get("geometry_layer")
            and digest(folder / metadata["geometry_layer"]) != metadata["geometry_sha256"]
        ):
            raise ValueError("厂房布局已变化，需重新建图")
        for name, expected in metadata.get("map_files", {}).items():
            if digest(folder / name) != expected:
                raise ValueError("当前地图与建图记录不符 " + name)
        for name, expected in metadata.get("process_bay", {}).get("static_layer_sha256", {}).items():
            if digest(folder / "process_assets" / name) != expected:
                raise ValueError("管廊设备与建图记录不符 " + name)
        for layer, expected in metadata.get("cabinet_layers", {}).items():
            if digest(layer) != expected:
                raise ValueError("动力柜依赖层已更改 " + layer)
        if args.action == "view":
            import omni.usd
            from omni.kit.viewport.utility import get_active_viewport

            if not omni.usd.get_context().open_stage(str(folder / metadata["scene"])):
                raise RuntimeError("场景打开失败")
            for _ in range(8):
                app.update()
            get_active_viewport().camera_path = "/World/Cameras/Overview"
            from .panel import CabinetPanel

            panel = CabinetPanel(omni.usd.get_context(), folder / "manual")
            try:
                while app.is_running():
                    app.update()
                    panel.tick()
            finally:
                panel.close()
            return
        from .cabinet import CabinetState, operate
        from .trial import FactoryWorld, Navigator, SceneViews

        grid = Grid.load(folder)
        out = (args.output or folder / "runs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")).resolve()
        out.mkdir(exist_ok=False, parents=True)
        package = (folder / metadata["cabinet"]).resolve(strict=True)
        if (
            digest(package) != metadata["cabinet_sha256"]
            or digest(folder / metadata["robot"]) != metadata["robot_sha256"]
        ):
            raise ValueError("柜体或整机来源与工厂清单不符")
        w = nav = views = None
        report = {
            "start": args.start,
            "goal": args.goal,
            "policy": args.policy,
            "scene_sha256": metadata["scene_sha256"],
            "robot_sha256": metadata["robot_sha256"],
            "cabinet_sha256": metadata["cabinet_sha256"],
            "success": False,
        }
        try:
            w = FactoryWorld(
                app, folder / metadata["scene"], metadata["goals"][args.start]["xy_yaw_deg"], gui
            )
            if gui:
                from omni.kit.viewport.utility import get_active_viewport

                get_active_viewport().camera_path = "/World/Cameras/Overview"
            asset = CabinetState(
                w.stage, w.sim.get_physics_sim_view(), w.sim.get_simulation_time, w.pose
            )
            atomic_json(out / "map_checks.json", check_landmarks(w.stage, grid, metadata["goals"]))
            if not args.no_images:
                views = SceneViews(w.stage)
                views.save(w, "Overview", out / "overview.png")
                views.save(w, "Aisle", out / "aisle.png")
            nav = Navigator(w, grid, out)
            goals = metadata["goals"]
            accessible = {
                key: grid.plan(w.pose()[:2], item["xy_yaw_deg"][:2], nav.blocked)
                for key, item in goals.items()
            }
            atomic_json(out / "goal_routes.json", accessible)
            targets = [goals[args.goal]["xy_yaw_deg"][:2]]
            if args.goal == "cabinet" and args.start not in ("cabinet", "approach"):
                targets.insert(0, goals["approach"]["xy_yaw_deg"][:2])
            initial = asset.snapshot()
            atomic_json(out / "initial.json", initial)
            if args.goal == "cabinet":
                normal = asset.face()[1]
                goal_yaw = math.atan2(-normal[1], -normal[0])
            else:
                goal_yaw = math.radians(goals[args.goal]["xy_yaw_deg"][2])
            report["navigation"] = nav.go(targets, goal_yaw)
            before = asset.snapshot()
            atomic_json(out / "before.json", before)
            atomic_json(
                out / "progress.json",
                {
                    "phase": "已驻车",
                    "sim_time_s": before["sim_time_s"],
                    "base_xy_yaw_rad": before["base_xy_yaw_rad"],
                },
            )
            report["before"] = before
            if views:
                views.save(w, "Control", out / "before.png")
                for camera, photo in (("Gallery", "process_bay.png"), ("SwitchgearAisle", "switchgear_aisle.png")):
                    if camera in views.views:
                        views.save(w, camera, out / photo)
            if args.goal == "cabinet":
                if gui:
                    get_active_viewport().camera_path = "/World/Cameras/Cabinet"
                report["operation"] = operate(w, asset, args.policy, out, views)
            after = asset.snapshot()
            atomic_json(out / "after.json", after)
            report["after"] = after
            report["changed_controls"] = [
                k
                for k in before["controls"]
                if after["controls"][k]["state"] != before["controls"][k]["state"]
            ]
            if views:
                views.save(w, "Control", out / "after.png")
            report["success"] = report.get("operation", {}).get("success", True)
        except Exception as exc:
            report["error"] = str(exc)
            if w is not None and "asset" in locals():
                report["last_observed"] = asset.snapshot()
            raise
        finally:
            if nav is not None:
                atomic_json(
                    out / "navigation_trace.json",
                    {
                        "columns": [
                            "time_s",
                            "x_m",
                            "y_m",
                            "yaw_rad",
                            "wheel_0_rad",
                            "wheel_1_rad",
                            "wheel_2_rad",
                            "wheel_3_rad",
                        ],
                        "wheels": [w.names[i] for i in w.wheels],
                        "planned_xy_m": nav.plan,
                        "samples": nav.trace,
                        "drive_transitions": nav.transitions,
                    },
                )
                render_map(
                    grid,
                    out / "route.png",
                    metadata["goals"],
                    nav.plan,
                    [(r[1], r[2]) for r in nav.trace],
                )
            atomic_json(out / "result.json", report)
            last = report.get("after") or report.get("last_observed") or report.get("before") or {}
            atomic_json(
                out / "progress.json",
                {
                    "phase": "已结束",
                    "success": report["success"],
                    "sim_time_s": last.get("sim_time_s"),
                    "base_xy_yaw_rad": last.get("base_xy_yaw_rad"),
                    "indicator": last.get("indicator"),
                    "result": "result.json",
                },
            )
            write_report(folder, out, report)
            if out.parent == folder / "runs":
                write_index(folder)
            print(out, report["success"], report.get("error", ""), flush=True)
            if views:
                views.close()
            if w:
                w.close()
        if not report["success"] and args.policy != "hold":
            raise RuntimeError("工厂任务未通过")
    except BaseException:
        exit_code = 1
        traceback.print_exc()
        raise
    finally:
        app.close(exit_code=exit_code)


if __name__ == "__main__":
    main()
