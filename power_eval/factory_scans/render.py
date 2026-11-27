"""用 Isaac Sim 6.2 在各自机位拍摄资产模型或独立的原始扫描。"""

import argparse
import json
import time


def _render():
    parser = argparse.ArgumentParser()
    parser.add_argument("scene")
    parser.add_argument("mode", choices=("reference", "editable"))
    args = parser.parse_args()
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "disable_viewport_updates": True,
            "renderer": "RayTracedLighting",
            "width": 960,
            "height": 600,
            "extra_args": ["--/exts/isaacsim.physics.newton/auto_switch_on_startup=false"],
        }
    )
    import carb
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from PIL import Image
    from pxr import UsdGeom

    from power_eval.protocol import atomic_json, digest

    from .designs import LAYOUTS
    from .geometry import camera_prim
    from .sources import OUTPUT

    folder = (LAYOUTS if args.mode == "editable" else OUTPUT) / args.scene
    pose_file = (
        folder / "reference_views.json"
        if args.mode == "reference" and (folder / "reference_views.json").is_file()
        else folder / "views.json"
    )
    poses = json.loads(pose_file.read_text())
    input_file = folder / ("reference.usda" if args.mode == "reference" else "world.usda")
    out = folder / ("photographs" if args.mode == "reference" else "inspection")
    out.mkdir(exist_ok=True)
    ctx = omni.usd.get_context()
    product = ann = None
    try:
        if not ctx.open_stage(str(input_file.resolve())):
            raise RuntimeError(str(input_file))
        for _ in range(8):
            app.update()
        s = ctx.get_stage()
        s.SetEditTarget(s.GetSessionLayer())
        settings = carb.settings.get_settings()
        settings.set("/rtx/post/histogram/enabled", False)
        settings.set("/rtx/post/tonemap/op", 2)
        settings.set("/rtx/post/registeredCompositing/invertColorCorrection", True)
        settings.set("/rtx/post/registeredCompositing/invertToneMap", True)
        names = ["overview", "aisle"]
        cam_path = "/World/ReviewCamera"
        camera_prim(s, cam_path, poses["views"][names[0]])
        rep.orchestrator.set_capture_on_play(False)
        product = rep.create.render_product(cam_path, tuple(poses["resolution"]))
        ann = rep.AnnotatorRegistry.get_annotator("rgb")
        ann.attach([product])

        def capture(warm):
            prev = None
            stable = 0
            t = time.monotonic()
            for i in range(220 if warm else 32):
                rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
                result = ann.get_data()
                a = np.asarray(result.get("data") if isinstance(result, dict) else result)
                if a.ndim != 3 or a.shape[0] != poses["resolution"][1]:
                    continue
                a = np.ascontiguousarray(a[:, :, :3])
                sample = a[::10, ::10].astype(float)
                diff = 999.0 if prev is None else abs(sample - prev).mean()
                stable = stable + 1 if diff < 2.0 else 0
                if i >= (14 if warm else 5) and stable >= 2 and (not warm or a.std() > 7):
                    return a
                prev = sample
                if time.monotonic() - t > 135:
                    break
            if prev is None:
                raise RuntimeError("未收到 Isaac RGB")
            return a

        stats = {}
        for idx, name in enumerate(names):
            camera_prim(s, cam_path, poses["views"][name.removeprefix("audit_")])
            img = capture(idx == 0)
            path = out / (name + ".jpg")
            Image.fromarray(img).save(path, quality=94, subsampling=0)
            stats[name] = {
                "mean_rgb": img.mean(axis=(0, 1)).round(2).tolist(),
                "std": round(float(img.std()), 2),
                "sha256": digest(path),
            }
            print(args.scene, args.mode, name, stats[name]["std"], flush=True)
        if args.mode == "reference":
            camera_prim(s, cam_path, poses["views"]["overview"])
            volume = s.GetPrimAtPath("/World/OriginalScan")
            UsdGeom.Imageable(volume).MakeInvisible()
            empty = capture(False)
            ref = np.asarray(Image.open(out / "overview.jpg")).astype(float)
            contrast = np.abs(ref - empty).mean()
            if contrast < 7 or stats["overview"]["std"] < 8:
                raise RuntimeError(f"原始体积隐藏前后差异不足 {contrast:.2f}")
            stats["volume_hidden_mae"] = float(contrast)
        else:
            camera_prim(s, cam_path, poses["cabinets"])
            both = capture(False)
            photo = out / "cabinets.jpg"
            Image.fromarray(both).save(photo, quality=94, subsampling=0)
            visibility = {}
            for name in ("D3", "PowerCabinet"):
                body = UsdGeom.Imageable(s.GetPrimAtPath("/World/" + name))
                body.MakeInvisible()
                without = capture(False)
                body.MakeVisible()
                pixels = np.abs(both.astype(float) - without).mean(axis=2) > 22
                if pixels.sum() < 0.008 * pixels.size:
                    raise RuntimeError(f"{name} 在双柜查看机位中的可见面积过小")
                visibility[name] = {
                    "visible_pixels": int(pixels.sum()),
                    "mean_difference": round(float(np.abs(both.astype(float) - without).mean()), 3),
                }
            stats["cabinets"] = {"sha256": digest(photo), "individual_hide_test": visibility}
        atomic_json(
            out / "renders.json",
            {
                "engine": "Isaac Sim 6.2 RTX",
                "mode": args.mode,
                "source": str(input_file.resolve()),
                "layers_sha256": {
                    n: digest(folder / n)
                    for n in (
                        ("world.usda", "cabinets.usda", "environment.usda")
                        if args.mode == "editable"
                        else ("reference.usda",)
                    )
                },
                "samples": stats,
            },
        )
    finally:
        if ann is not None:
            ann.detach([product])
        if product is not None:
            product.destroy()
        ctx.close_stage()
        for _ in range(3):
            app.update()
        app.close()


def main():
    import fcntl

    from .designs import LAYOUTS

    directory = LAYOUTS / "operations"
    directory.mkdir(parents=True, exist_ok=True)
    # 两个批次可以并行准备网格，原生 RTX 渲染串行，避免同一块卡加载多个完整 NuRec。
    with (directory / "renderer.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        _render()


if __name__ == "__main__":
    main()
