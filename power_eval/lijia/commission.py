"""礼嘉实景的车轮导航与原始高斯、H012、双柜分别显隐取证。"""


def main():
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "disable_viewport_updates": True,
            "renderer": "RayTracedLighting",
            "width": 960,
            "height": 600,
        }
    )
    import json
    import math

    import numpy as np
    import omni.physx
    import omni.replicator.core as rep
    from PIL import Image
    from pxr import Usd, UsdGeom, UsdVol

    from power_eval.factory.grid import Grid, render_map
    from power_eval.factory.scene import CABINET_PRIM, ROBOT_PRIM
    from power_eval.factory.trial import FactoryWorld, Navigator
    from power_eval.factory_scans.geometry import camera_prim
    from power_eval.protocol import atomic_json, digest

    from . import DIRECTORY, SCENE

    out = DIRECTORY / "verification"
    out.mkdir(parents=True, exist_ok=True)
    meta = json.loads((DIRECTORY / "scene.json").read_text())
    goals = meta["goals"]
    w = None
    product = annot = None
    try:
        w = FactoryWorld(app, SCENE, goals["start"]["xy_yaw_deg"])
        grid = Grid.load(DIRECTORY)
        nav = Navigator(w, grid, out)
        # 平移全程由舵轮和车轮的物理驱动完成，中途不重置根位姿。
        result = nav.go([goals["cabinet"]["xy_yaw_deg"][:2]], math.pi)
        atomic_json(out / "navigation.json", result)
        atomic_json(
            out / "navigation_trace.json",
            {
                "columns": [
                    "sim_s",
                    "x_m",
                    "y_m",
                    "yaw_rad",
                    "wheel_fl",
                    "wheel_fr",
                    "wheel_rl",
                    "wheel_rr",
                ],
                "samples": nav.trace,
            },
        )
        route = nav.plan
        render_map(
            grid,
            DIRECTORY / "navigation_measured.png",
            {**goals, "D3": {"name": "D3 根原点", "xy_yaw_deg": [0.05, 1.55, 0]}},
            route,
            [p[1:3] for p in nav.trace],
            survey=True,
        )
        print("navigation", result, flush=True)
        with Usd.EditContext(w.stage, w.stage.GetSessionLayer()):
            stage = w.stage
            volumes = [p for p in stage.Traverse() if p.IsA(UsdVol.Volume)]
            assert len(volumes) == 1 and str(volumes[0].GetPath()).startswith("/World/LijiaScan/")
            scan = UsdGeom.Imageable(stage.GetPrimAtPath("/World/LijiaScan"))
            original = Usd.Stage.Open(meta["scan"]["entry_usd"])
            raw = original.GetPrimAtPath("/World/gauss")
            for name in ("omni:nurec:crop:minBounds", "omni:nurec:crop:maxBounds"):
                assert volumes[0].GetAttribute(name).Get() == raw.GetAttribute(name).Get()
            camera = "/World/VerificationCamera"
            cam = camera_prim(stage, camera, {"eye": [2.4, 2.0, 1.28], "target": [0, 1.55, 1.10]})
            rep.orchestrator.set_capture_on_play(False)
            product = rep.create.render_product(camera, (960, 600))
            annot = rep.AnnotatorRegistry.get_annotator("rgb")
            annot.attach([product])
            omni.physx.get_physx_interface().update_transformations(False, True, True, False)

            def image():
                before = w.sim.get_simulation_time()
                prev = None
                stable = 0
                for i in range(100):
                    rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
                    data = np.asarray(annot.get_data())
                    if data.ndim != 3 or data.shape[:2] != (600, 960):
                        continue
                    arr = np.ascontiguousarray(data[:, :, :3])
                    coarse = arr[::12, ::12].astype("f")
                    stable = (
                        stable + 1 if prev is not None and np.abs(coarse - prev).mean() < 1.6 else 0
                    )
                    prev = coarse
                    if i >= 9 and stable >= 2 and arr.std() > 6:
                        break
                else:
                    raise RuntimeError("原生 RGB 未收敛")
                assert w.sim.get_simulation_time() == before
                return arr

            shots = {}
            for n, src in [
                ("overview", "Overview"),
                ("aisle", "Aisle"),
                ("workcell", "Cabinet"),
                ("survey", "Gallery"),
                ("button", "Control"),
                ("d3", None),
            ]:
                if src:
                    authored = UsdGeom.Camera.Get(stage, "/World/Cameras/" + src)
                    cam.MakeMatrixXform().Set(
                        UsdGeom.XformCache().GetLocalToWorldTransform(authored.GetPrim())
                    )
                    cam.CreateFocalLengthAttr(authored.GetFocalLengthAttr().Get())
                else:
                    cam = camera_prim(
                        stage, camera, {"eye": [3.15, 1.97, 1.29], "target": [-0.13, 1.55, 1.02]}
                    )
                    cam.CreateFocalLengthAttr(15.5)
                arr = image()
                file = out / (n + ".jpg")
                Image.fromarray(arr).save(file, quality=94, subsampling=0)
                shots[n] = {
                    "sha256": digest(file),
                    "mean": round(float(arr.mean()), 2),
                    "std": round(float(arr.std()), 2),
                }
            authored = UsdGeom.Camera.Get(stage, "/World/Cameras/Overview")
            cam.MakeMatrixXform().Set(
                UsdGeom.XformCache().GetLocalToWorldTransform(authored.GetPrim())
            )
            cam.CreateFocalLengthAttr(authored.GetFocalLengthAttr().Get())
            both = image()
            visibility = {}
            for n, p in [
                ("original_scan", scan),
                ("H012", UsdGeom.Imageable(stage.GetPrimAtPath(ROBOT_PRIM))),
                ("cab_01", UsdGeom.Imageable(stage.GetPrimAtPath(CABINET_PRIM))),
                ("d3_01", UsdGeom.Imageable(stage.GetPrimAtPath("/World/D3"))),
            ]:
                p.MakeInvisible()
                without = image()
                diff = np.abs(both.astype("f") - without).mean(2)
                p.MakeVisible()
                visibility[n] = {
                    "changed_pixels_gt_18": int(np.sum(diff > 18)),
                    "mean_difference": round(float(diff.mean()), 3),
                }
            if visibility["original_scan"]["mean_difference"] < 12 or any(
                x["changed_pixels_gt_18"] < 300 for x in visibility.values()
            ):
                raise RuntimeError("总览缺少实景或模型 " + str(visibility))
            atomic_json(
                out / "native_views.json",
                {
                    "engine": "Isaac Sim 6.2 RTX",
                    "source": str(SCENE.resolve()),
                    "gaussians": meta["scan"]["original_gaussians"],
                    "source_sha256": meta["scan"]["gaussian_sha256"],
                    "same_source_bounds": True,
                    "rgb": shots,
                    "individual_visibility": visibility,
                },
            )
    finally:
        if annot is not None:
            annot.detach([product])
        if product is not None:
            product.destroy()
        if w is not None:
            w.close()
        app.close()


if __name__ == "__main__":
    main()
