"""中文菜单入口；所有加载从普通app更新调度，不在GUI回调中重入步进。"""
import asyncio
import json
import sys
import uuid
from pathlib import Path

import carb
import carb.settings
import omni.ext
import omni.kit.actions.core
import omni.kit.app
import omni.timeline
import omni.ui as ui
import omni.usd
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items

from .controller import attach_current


class ValveSmokeExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self._ext_id = ext_id
        self._alive = True
        self._pending = False
        self._operation = None
        self._link = None
        self._window = None
        self._label = None
        self._root = Path(__file__).resolve().parents[2]
        self._menus = [MenuItemDescription(name='工厂阀门烟雾', onclick_action=(ext_id, 'open_factory'))]
        omni.kit.actions.core.get_action_registry().register_action(
            ext_id, 'open_factory', self._request_open, display_name='打开工厂阀门烟雾',
            description='打开工厂场景、启动烟雾联动并显示控制面板')
        add_menu_items(self._menus, '仿真工具')
        self._subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._dispatch, name='工厂阀门烟雾菜单调度')

    def _request_open(self):
        if self._operation is None or self._operation.done():
            self._pending = True

    def _dispatch(self, _event):
        if self._pending and self._alive and (self._operation is None or self._operation.done()):
            self._pending = False
            self._operation = asyncio.ensure_future(self._open_factory())

    def _status(self, text):
        if not self._alive:
            return
        if self._window is None:
            self._window = ui.Window('工厂阀门烟雾 · 场景加载', width=460, height=130)
            with self._window.frame:
                with ui.VStack(padding=15, spacing=10):
                    self._label = ui.Label(text, word_wrap=True)
        else:
            self._window.visible = True
            self._label.text = text

    def _output(self):
        entry = self._root.parents[1] / 'outputs'
        if entry.is_symlink() and not entry.is_dir():
            raise RuntimeError('数据盘outputs链接不可用，请检查数据盘挂载')
        directory = entry / 'valve_smoke'
        directory.mkdir(parents=True, exist_ok=True)
        return directory

    def _backup_stage(self, stage):
        """切换场景前保留未保存层；副本引用改为原层解析路径，便于恢复。"""
        from pxr import Sdf, UsdUtils
        if stage is None:
            return
        root, session = stage.GetRootLayer(), stage.GetSessionLayer()
        if not root.dirty and not session.dirty:
            return
        directory = self._output() / 'scene_backups' / uuid.uuid4().hex
        directory.mkdir(parents=True)
        for name, layer in (('root', root), ('session', session)):
            copy = Sdf.Layer.CreateAnonymous()
            copy.TransferContent(layer)
            UsdUtils.ModifyAssetPaths(copy, lambda path, owner=layer: Sdf.ComputeAssetPathRelativeToLayer(owner, path) if path else path)
            copy.Export(str(directory / (name + '.usda')))
        (directory / 'origin.json').write_text(json.dumps(
            {'root': root.identifier, 'session': session.identifier}, ensure_ascii=False, indent=2))

    async def _open_factory(self):
        try:
            ctx = omni.usd.get_context()
            stage = ctx.get_stage()
            binding = stage.GetPrimAtPath('/World/ValveSmokeDemo') if stage else None
            reuse = bool(binding and binding.GetCustomDataByKey('valveSmokeBinding')
                         and stage.GetPrimAtPath('/World/FactoryEnvironment'))
            if not reuse:
                # RouteManager持有World/机器人视图时不能从外部悄悄替换底层stage。
                server = sys.modules.get('standalone_server')
                if server is not None and getattr(server, 'EXECUTOR', None) is not None:
                    raise RuntimeError('当前场景由RouteManager机器人服务管理，请在独立Isaac Sim窗口打开工厂演示')
                value = carb.settings.get_settings().get('/exts/routemanager.valve_smoke/scene_path')
                scene = Path(value).expanduser() if value else self._root / 'data/factory_valve_smoke.usda'
                if not scene.is_file():
                    raise RuntimeError('工厂场景文件不存在：' + str(scene))
                self._status('正在打开工厂场景，请稍候……')
                self._backup_stage(stage)
                if self._link:
                    self._link.close(stop_emission=True, hold=True)
                    self._link = None
                opened = await ctx.open_stage_async(str(scene))
                if not opened[0]:
                    raise RuntimeError('工厂场景打开失败：' + str(opened))
                await omni.kit.app.get_app().next_update_async()
            if not self._alive:
                return
            self._link = attach_current(self._output())
            self._link.command_view('wide')
            omni.timeline.get_timeline_interface().play()
            if self._window:
                self._window.visible = False
        except asyncio.CancelledError:
            raise
        except Exception as error:
            carb.log_error('工厂阀门烟雾：' + str(error))
            self._status('打开失败：' + str(error))

    def on_shutdown(self):
        self._alive = False
        self._pending = False
        if self._subscription:
            self._subscription.unsubscribe()
            self._subscription = None
        if self._operation and not self._operation.done():
            self._operation.cancel()
        if self._link:
            self._link.close(stop_emission=True, hold=True)
            self._link = None
        remove_menu_items(self._menus, '仿真工具')
        omni.kit.actions.core.get_action_registry().deregister_all_actions_for_extension(self._ext_id)
        if self._window:
            self._window.destroy()
            self._window = None
        self._label = None
