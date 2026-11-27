"""在同一个 Isaac 窗口切换独立搭建的厂房。网页和 Kit 菜单共用指令。"""


def main():
    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": False,
            "hide_ui": False,
            "width": 1280,
            "height": 720,
            "renderer": "RayTracedLighting",
        }
    )
    import time
    from functools import partial

    import carb.windowing
    import omni.appwindow
    import omni.usd
    from omni.kit.menu.utils import (
        MenuItemDescription,
        add_menu_items,
        remove_menu_items,
    )
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Tf, Usd, UsdGeom

    from power_eval.gui_demo import read
    from power_eval.protocol import atomic_json

    from .designs import DESIGNS, LABELS, LAYOUTS
    from .sources import SITES
    from .viewer_control import check, open_view

    def protect_sources(file, editable):
        # 在 Kit 打开前锁住发布层。编辑操作继续在专属 working.usda 写覆盖，
        # 视口生成的相机参数及 OmniGraph 瞬态状态不会污染发布模型。
        opened = Usd.Stage.Open(str(file))
        for layer in opened.GetUsedLayers():
            if not layer.anonymous and (not editable or layer != opened.GetRootLayer()):
                layer.SetPermissionToEdit(False)
                layer.SetPermissionToSave(False)
        return opened

    def working_layer(file):
        target = file.with_name("working.usda")
        if not target.is_file():
            work = Usd.Stage.CreateNew(str(target))
            work.GetRootLayer().subLayerPaths = [file.name]
            work.SetDefaultPrim(work.GetPrimAtPath("/World"))
            UsdGeom.SetStageMetersPerUnit(work, 1.0)
            UsdGeom.SetStageUpAxis(work, "Z")
            work.GetRootLayer().Save()
        return target

    folder = LAYOUTS / "viewer"
    ctx = omni.usd.get_context()
    current = None
    last = None
    next_poll = 0.0
    groups = [
        ("现场布局", SITES, "editable"),
        ("独立设计", DESIGNS, "editable"),
        ("原始 3DGS 对照", SITES, "reference"),
    ]
    menus = [
        MenuItemDescription(
            name=label,
            sub_menu=[
                MenuItemDescription(
                    name=LABELS[key], onclick_fn=partial(open_view, key, mode, "overview")
                )
                for key in keys
            ],
        )
        for label, keys, mode in groups
    ]
    add_menu_items(menus, "工厂场景")
    try:
        while app.is_running():
            app.update()
            now = time.monotonic()
            if now < next_poll:
                continue
            next_poll = now + 0.18
            req = read(folder / "request.json")
            if not req or req.get("id") == last:
                continue
            last = req["id"]
            info = {k: req[k] for k in ("site", "mode", "view")}
            info["request"] = last
            try:
                file = check(req["site"], req["mode"], req["view"])
                if req["mode"] == "editable":
                    file = working_layer(file)
                opening = file != current
                if opening:
                    prev = ctx.get_stage()
                    if current and prev:
                        working = prev.GetRootLayer()
                        if current.name == "working.usda" and working.dirty and not working.Save():
                            raise OSError("工作副本保存失败，当前场景仍打开。")
                    guarded = protect_sources(file, req["mode"] == "editable")
                    atomic_json(folder / "state.json", {**info, "status": "opening"})
                    if not ctx.open_stage(str(file)):
                        raise OSError("无法打开场景")
                    s = ctx.get_stage()
                    del guarded
                    s.SetEditTarget(s.GetSessionLayer())
                    for _ in range(12):
                        app.update()
                    current = file
                s = ctx.get_stage()
                cam = "/World/Views/" + req["view"]
                if not UsdGeom.Camera.Get(s, cam):
                    raise ValueError("该场景缺少所选机位")
                s.SetEditTarget(s.GetSessionLayer())
                # Kit 会调整当前相机的 API。使用匿名会话的取景相机，可自由移动，
                # 并保留磁盘中设计机位的光学参数与变换。
                source = UsdGeom.Camera.Get(s, cam)
                session_path = "/OmniverseKit_FactoryViews/" + req["view"]
                view_cam = UsdGeom.Camera.Define(s, session_path)
                view_cam.MakeMatrixXform().Set(
                    UsdGeom.XformCache().GetLocalToWorldTransform(source.GetPrim())
                )
                for attr_name in (
                    "focalLength",
                    "horizontalAperture",
                    "verticalAperture",
                    "clippingRange",
                    "projection",
                ):
                    view_cam.GetPrim().GetAttribute(attr_name).Set(
                        source.GetPrim().GetAttribute(attr_name).Get()
                    )
                viewport = get_active_viewport()
                viewport.camera_path = session_path
                for _ in range(14 if opening else 4):
                    app.update()
                if str(viewport.camera_path) != session_path:
                    raise RuntimeError("未能切换原生视口")
                if req["mode"] == "editable":
                    s.SetEditTarget(s.GetRootLayer())
                win = omni.appwindow.get_default_app_window().get_window()
                w = carb.windowing.acquire_windowing_interface()
                w.set_window_title(
                    win,
                    LABELS[req["site"]]
                    + (" · 现场扫描对照" if req["mode"] == "reference" else " · 可编辑工厂"),
                )
                if w.is_window_minimized(win):
                    w.restore_window(win)
                w.focus_window(win)
                atomic_json(
                    folder / "state.json",
                    {
                        **info,
                        "status": "ready",
                        "stage": s.GetRootLayer().realPath,
                        "camera": str(viewport.camera_path),
                        "source_camera": cam,
                        "has_scan_volume": bool(s.GetPrimAtPath("/World/OriginalScan")),
                    },
                )
            except (OSError, ValueError, RuntimeError, Tf.ErrorException) as exc:
                atomic_json(folder / "state.json", {**info, "status": "error", "detail": str(exc)})
    finally:
        remove_menu_items(menus, "工厂场景")
        atomic_json(folder / "state.json", {"status": "closed"})
        app.close()


if __name__ == "__main__":
    main()
