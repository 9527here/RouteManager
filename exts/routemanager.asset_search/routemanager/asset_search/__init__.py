"""Isaac Sim 编辑器中的中文资产选择与 USD 引用。"""
import asyncio
import os
import sys
from pathlib import Path

import omni.ext
import omni.kit.actions.core
import omni.kit.commands
import omni.timeline
import omni.ui as ui
import omni.usd
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items
from omni.usd.commands.usd_commands import CreateReferenceCommand
from pxr import Sdf, Tf, Usd

from . import catalog


class RouteManagerImportAssetCommand(CreateReferenceCommand):
    def __init__(self, usd_context, path_to, asset_path, simready):
        super().__init__(usd_context, path_to, asset_path, instanceable=False, select_prim=True)
        self._simready = simready

    def do(self):
        super().do()
        try:
            prim = self._usd_context.get_stage().GetPrimAtPath(self._path_to)
            if self._simready:
                sets = prim.GetVariantSets()
                for name, selection in (("Physics", "physics"), ("PhysX", "Enabled")):
                    variant = sets.GetVariantSet(name)
                    if selection in variant.GetVariantNames() and not variant.SetVariantSelection(selection):
                        raise ValueError(f"无法启用物理变体 {name}")
        except Exception:
            super().undo()
            raise


def editable_stage(context):
    stage = context.get_stage()
    if not stage:
        raise ValueError("请先打开或新建场景")
    if omni.timeline.get_timeline_interface().is_playing():
        raise ValueError("请先暂停仿真，再导入资产")
    # 托管工作站有持久物理视图，新增机构可能使现有关节控制失效。
    server = sys.modules.get("standalone_server")
    executor = getattr(server, "EXECUTOR", None)
    if getattr(executor, "articulation", None) is not None:
        raise ValueError("工作站正在管理机器人。背景请用 Genie／SimScene 面板，机构请在独立编辑场景中导入")
    return stage


def import_asset(asset, file_path, context, parent_path=None):
    stage = editable_stage(context)
    src = Usd.Stage.Open(str(file_path), load=Usd.Stage.LoadNone)
    if not src or not src.GetDefaultPrim():
        raise ValueError(f"USD 缺少可引用的默认物体：{file_path.name}")
    root = stage.GetDefaultPrim()
    parent = Sdf.Path(parent_path) if parent_path else (root.GetPath() if root else Sdf.Path.absoluteRootPath)
    path = omni.usd.get_stage_next_free_path(stage, str(parent.AppendChild(Tf.MakeValidIdentifier(asset.name))), False)
    ok, _ = omni.kit.commands.execute("RouteManagerImportAsset", usd_context=context, path_to=Sdf.Path(path),
                                      asset_path=str(file_path), simready=asset.source == catalog.SOURCES[1])
    if not ok:
        raise RuntimeError("Isaac Sim 导入 USD 失败，请查看控制台")
    return path


class AssetSearchExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self._web_bridge = None
        self._task = None
        self._editor_task = None
        self.window = None
        self.hits = []
        self._ext_id = ext_id
        omni.kit.actions.core.get_action_registry().register_action(
            ext_id, "open_search", self.open_window, display_name="中文资产搜索")
        omni.kit.actions.core.get_action_registry().register_action(
            ext_id, "open_asset_site", self.open_asset_site, display_name="中文资产库网站")
        self._menus = [MenuItemDescription(name="中文资产搜索", onclick_action=(ext_id, "open_search")),
                       MenuItemDescription(name="中文资产库网站", onclick_action=(ext_id, "open_asset_site"))]
        omni.kit.commands.register(RouteManagerImportAssetCommand)
        add_menu_items(self._menus, "仿真工具")
        # 网站只提交文件引用；读写场景仍由 Kit 主线程完成，与原有窗口共用导入约束。
        try:
            if str(catalog.PROJECT) not in sys.path:
                sys.path.insert(0, str(catalog.PROJECT))
            import importlib
            from asset_library import catalog as web_catalog
            importlib.reload(web_catalog)
            from asset_library import kit_bridge
            importlib.reload(kit_bridge)
            self._web_bridge = kit_bridge.KitBridge(import_asset, editable_stage)
        except Exception as exc:
            import carb
            carb.log_warn(f"中文资产网站连接未启动：{exc}")

    def open_asset_site(self):
        import webbrowser
        webbrowser.open("http://127.0.0.1:18790/")

    def open_window(self):
        if self.window:
            self.window.visible = True
            return
        self.window = ui.Window("中文资产搜索", width=640, height=380)
        with self.window.frame:
            with ui.VStack(spacing=7):
                with ui.HStack(height=27, spacing=6):
                    ui.Label("资产库", width=65)
                    self.source = ui.ComboBox(0, *catalog.SOURCES)
                with ui.HStack(height=30, spacing=6):
                    ui.Label("搜索词", width=65)
                    self.query = ui.StringField()
                    if sys.platform.startswith("linux"):
                        self.query.set_mouse_pressed_fn(self._query_clicked)
                        ui.Button("中文输入", width=85, clicked_fn=self.open_input)
                    self.search_button = ui.Button("搜索", width=75, clicked_fn=self.start_search)
                self.status = ui.Label("输入中文、英文或资产编号，例如「急停按钮」「带旋钮的示波器」。",
                                       height=50, word_wrap=True)
                self.results = ui.Frame(height=30)
                self._show_results([])
                self.other_button = ui.Button("查看其他库的结果", height=26, clicked_fn=self.show_alternatives)
                self.other_button.visible = False
                self.import_button = ui.Button("导入所选资产到当前场景", height=32, clicked_fn=self.start_import)
                self.import_button.enabled = False
                ui.Label("在线资产首次导入时下载。导入后可在场景树中移动，也可用 Ctrl+Z 撤销。",
                         height=44, word_wrap=True)

    def _show_results(self, hits):
        self.hits = hits
        labels = [f"{a.source} ｜ {a.label}" + (f" ｜ {a.name}" if a.label != a.name else "") for a in hits]
        self.results.clear()
        with self.results:
            self.picker = ui.ComboBox(0, *(labels or ["暂无结果"]))

    def _query_clicked(self, x, y, button, modifiers):
        if button == 0:
            self.open_input()

    def open_input(self):
        if self._editor_task and not self._editor_task.done():
            return
        self._editor_task = asyncio.ensure_future(self._edit_query())

    async def _edit_query(self):
        env = os.environ.copy()
        for key in ("LD_LIBRARY_PATH", "LD_PRELOAD", "PYTHONHOME", "PYTHONPATH", "VIRTUAL_ENV",
                    "GI_TYPELIB_PATH", "GTK_PATH", "GDK_PIXBUF_MODULE_FILE"):
            env.pop(key, None)
        process = None
        try:
            process = await asyncio.create_subprocess_exec(
                "/usr/bin/python3", str(Path(__file__).with_name("system_input.py")), self.query.model.get_value_as_string(),
                env=env, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
            stdout, stderr = await process.communicate()
            if process.returncode == 2:
                return
            if process.returncode:
                raise RuntimeError(stderr.decode("utf-8", "replace").strip() or "系统输入窗口未能打开")
            value = stdout.decode("utf-8").strip()
            if value:
                self.query.model.set_value(value)
                self.start_search()
        except (OSError, RuntimeError) as exc:
            self.status.text = f"系统输入窗口未能使用：{exc}"
        finally:
            if process and process.returncode is None:
                process.terminate()
                await process.wait()

    def show_alternatives(self):
        rows, total = self._alternatives
        sources = {a.source for a in rows}
        source = next(iter(sources)) if len(sources) == 1 else catalog.SOURCES[0]
        self.source.model.get_item_value_model().set_value(catalog.SOURCES.index(source))
        self._show_results(rows)
        self.other_button.visible = False
        self.import_button.enabled = bool(rows)
        self.status.text = f"{source} 中找到 {total} 项，显示 {len(rows)} 项。"

    def _run(self, operation, search=False):
        if self._task and not self._task.done():
            if not search or not self._searching:
                return
            self._task.cancel()
        self._searching = search
        async def run():
            self.search_button.enabled = self.import_button.enabled = False
            try:
                await operation()
            except Exception as exc:
                self.status.text = f"操作未完成：{exc}"
            finally:
                if self.window and self._task is asyncio.current_task():
                    self.search_button.enabled = True
                    self.import_button.enabled = bool(self.hits)
        self._task = asyncio.ensure_future(run())

    def start_search(self):
        async def run():
            self._show_results([])
            self.other_button.visible = False
            query = self.query.model.get_value_as_string()
            source = catalog.SOURCES[self.source.model.get_item_value_model().get_value_as_int()]
            self.status.text = "正在查找资产……"
            rows, total, others, other_total, warnings = await asyncio.to_thread(catalog.search_with_alternatives, query, source)
            self._show_results(rows)
            self._alternatives = (others, other_total)
            self.status.text = f"找到 {total} 项，显示 {len(rows)} 项。" if rows else f"{source} 中未找到匹配资产。"
            if others:
                self.other_button.text = f"查看{'、'.join(dict.fromkeys(a.source for a in others))}的 {other_total} 项匹配"
                self.other_button.visible = True
            if warnings:
                self.status.text += " " + "；".join(warnings)
        self._run(run, search=True)

    def start_import(self):
        async def run():
            if not self.hits:
                return
            asset = self.hits[self.picker.model.get_item_value_model().get_value_as_int()]
            ctx = omni.usd.get_context()
            editable_stage(ctx)
            stage_id = ctx.get_stage_id()
            self.status.text = f"正在准备 {asset.name}……"
            path = await asyncio.to_thread(catalog.prepare, asset)
            if stage_id != ctx.get_stage_id():
                raise ValueError("准备期间场景已切换，请在当前场景重新点击导入")
            target = import_asset(asset, path, ctx)
            self.status.text = f"已导入 {asset.label}，场景路径为 {target}"
        self._run(run)

    def on_shutdown(self):
        if self._web_bridge:
            self._web_bridge.close()
            self._web_bridge = None
        if self._editor_task and not self._editor_task.done():
            self._editor_task.cancel()
        if self._task and not self._task.done():
            self._task.cancel()
        remove_menu_items(self._menus, "仿真工具")
        omni.kit.actions.core.get_action_registry().deregister_all_actions_for_extension(self._ext_id)
        if self.window:
            self.window.destroy()
            self.window = None
        omni.kit.commands.unregister(RouteManagerImportAssetCommand)
