"""从本实例的 HTTP、外部 ROS、原生取景和导航实测汇总交付证据。"""

import json
import tempfile
from pathlib import Path
from urllib.request import urlopen

import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom
from scipy.spatial.transform import Rotation

from power_eval.protocol import atomic_json, digest
from power_eval.unified.layout import build

from . import DIRECTORY, PORT, SCENE


def read(p):
    return json.loads(p.read_text())


def run():
    base = DIRECTORY.resolve()
    v = base / "verification"
    instance = Path(read(base / "active.json")["instance"])
    meta = read(base / "scene.json")
    desc = read(instance / "interfaces.json")
    pinned = read(base / "robot_pin.json")
    assert [len(d["joints"]) for d in read(base / "devices.json")["devices"]] == [11, 25]
    assert desc["layout"]["scene_version"] == meta["scene_version"]
    assert (
        desc["robot_layers"].get(meta["robot"])
        == meta["robot_sha256"]
        == pinned["files"]["humanoid_robot.usd"]
    )
    assert all(digest(base / pinned["folder"] / k) == h for k, h in pinned["files"].items())
    expected = read(v / "optical_depth_check.json")
    assert expected["maximum_optical_z_error_m"] < 0.00001 and expected["unsupported_is_nan"]
    assert read(v / "web_validation.json")["opened_from_lijia_catalog"]
    live = f"http://127.0.0.1:{PORT}"
    with urlopen(live + "/sim/ground_truth?object_ids=d3_01", timeout=5) as response:
        d3 = json.load(response)
    static = read(base / "d3_pose.json")
    pose = d3["objects"][0]["pose"]
    assert d3["objects"][0]["id"] == "d3_01" and np.allclose(
        pose["position"], static["map"]["position"], atol=1e-7
    )
    assert np.isclose(abs(np.dot(pose["orientation"], static["map"]["orientation"])), 1, atol=1e-7)
    entry = Usd.Stage.Open(str(SCENE.resolve()))
    xc = UsdGeom.XformCache()
    d3_prim = entry.GetPrimAtPath("/World/D3")
    composed = np.asarray(xc.GetLocalToWorldTransform(d3_prim))
    assert np.allclose(composed[3, :3], pose["position"])
    scan_to_map = np.asarray(xc.GetLocalToWorldTransform(entry.GetPrimAtPath("/World/LijiaScan")))
    d3_in_scan = composed @ np.linalg.inv(scan_to_map)
    assert np.allclose(d3_in_scan[3, :3], static["original_scan"]["position"], atol=1e-7)
    assert np.allclose(
        Rotation.from_quat(static["original_scan"]["orientation"]).as_matrix(),
        d3_in_scan[:3, :3].T,
        atol=1e-7,
    )
    atomic_json(v / "d3_ground_truth_after.json", d3)
    assert pose == read(v / "d3_ground_truth.json")["objects"][0]["pose"]
    # 用另一套显式 JSON 仅平移 D3，检查旧位置恢复通行、新位置出现占用。
    layout = read(base / "layout.json")
    layout["devices"][1]["pose"]["position"] = [4.0, 2.8, 0.0]
    with tempfile.TemporaryDirectory(dir=v) as tmp:
        place = Path(tmp)
        paths, grid, _ = build(layout, place, SCENE)
        original = np.asarray(Image.open(instance / "map.pgm"))
        moved = np.asarray(Image.open(place / "map.pgm"))
        configured = Usd.Stage.Open(str(place / "scene.usda"))
        moved_position = list(
            UsdGeom.XformCache()
            .GetLocalToWorldTransform(configured.GetPrimAtPath(paths["d3_01"]))
            .ExtractTranslation()
        )
        assert np.allclose(moved_position, [4, 2.8, 0])
        delta = {
            "freed_cells": int(np.sum((original == 0) & (moved == 254))),
            "new_occupied_cells": int(np.sum((original == 254) & (moved == 0))),
            "test_map_position_m": moved_position,
        }
        assert min(delta["freed_cells"], delta["new_occupied_cells"]) > 100
    figure = read(v / "native_views.json")
    assert figure["same_source_bounds"] and all(
        e["changed_pixels_gt_18"] > 300 for e in figure["individual_visibility"].values()
    )
    for name, props in figure["rgb"].items():
        assert digest(v / (name + ".jpg")) == props["sha256"]
    route = read(v / "navigation.json")
    assert route["reached"] and route["position_error_m"] < 0.027 and route["trace_length_m"] > 9.95
    button = read(v / "button/acceptance.json")
    sensor = read(v / "sensors/ros_sensors.json")
    controls = read(v / "controls.json")
    gui = read(v / "gui_validation.json")
    assert (
        button["passed"]
        and button["seed"] == 42
        and not button["initial_light"]
        and button["after_first_release"]
        and not button["after_second_release"]
    )
    assert [e["action"] for e in button["events"]] == ["press", "release", "press", "release"]
    phys = [
        json.loads(x)
        for x in (instance / "episodes" / button["episode_id"] / "physical_events.jsonl")
        .read_text()
        .splitlines()
    ]
    assert [e["seq"] for e in phys] == [1, 2, 3, 4] and all(
        e["pad_impulse_Ns"] > 0 and e["spring_target_m"] == 0 for e in (phys[0], phys[2])
    )
    atomic_json(v / "button/physical_events.json", phys)
    assert sensor["passed"] and sensor["joints"] == 49 and len(sensor["sensors"]) == 7
    assert controls["passed"] and gui["job"]["state"] == "passed" and gui["domain"] != button["domain"]
    assert gui["viewport"]["view"] == "row" and gui["camera_streams"] == "off"
    assert (
        controls["independent_peer"]["episode_id"] == button["episode_id"]
        and controls["independent_peer"]["events"] == 4
    )
    assert read(v / "idempotent_build.json")["entry_sha256"] == digest(SCENE)
    report = {
        "scene_version": read(base / "scene.json")["scene_version"],
        "full_nurec": figure["source_sha256"],
        "full_gaussians": figure["gaussians"],
        "d3_id": "d3_01",
        "pinned_h012_sha256": meta["robot_sha256"],
        "camera_optical_depth_check": expected,
        "d3_map": pose,
        "d3_original_scan": static["original_scan"],
        "cabinet_prim_in_standalone_usd": "/World/D3",
        "d3_position_verified_before_and_after": True,
        "tested_placement_override": delta,
        "map_resolution_m": grid.resolution,
        "physical_navigation": {
            k: route[k]
            for k in (
                "trace_length_m",
                "position_error_m",
                "heading_error_deg",
                "reached",
                "collision_shapes",
            )
        },
        "seed": 42,
        "episode_id": button["episode_id"],
        "button_events": button["events"],
        "press_stroke_mm": [p["stroke_mm"] for p in (phys[0], phys[2])],
        "repeat_initial_pose_error_m": button["initial_position_repeat_error_m"],
        "sensor_sim_hz": {
            "joint": sensor["joint_rate_sim_hz"],
            "rgb_depth_tf": sensor["complete_batch_received_hz"],
            "lidars": sensor["lidar"],
        },
        "seven_rgb_four_depth": True,
        "external_control_and_watchdogs": True,
        "domain_isolation": controls.get("independent_peer"),
        "full_ros_domain": button["domain"],
        "gui_ros_domain": gui["domain"],
        "fixed_pose_ground_reference": "实扫一层地面拟合；外参及雷达扫描配置为现行仿真规格，未经现场测量校准。",
    }
    atomic_json(v / "acceptance.json", report)
    print(
        json.dumps(
            {
                k: report[k]
                for k in ("d3_map", "full_gaussians", "physical_navigation", "press_stroke_mm")
            },
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    run()
