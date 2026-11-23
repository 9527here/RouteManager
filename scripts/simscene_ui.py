"""Genie/SimScene 场景方案入口；GUI 不直接操作 USD 或物理。"""
import json
import subprocess
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def open_window(executor):
    import omni.ui as ui
    import omni.kit.app
    from scripts.simscene_bridge import controller_python, clean_environment
    parent_window = getattr(executor, '_genie_window', None)
    if parent_window:
        parent_window.visible = False
    existing = getattr(executor, '_simscene_window', None)
    if existing:
        existing.visible = True
        return
    window = ui.Window('Genie 与 SimScene 场景方案', width=560, height=800)
    window.position_x = 30
    window.position_y = 65
    window.frame.style = {'font_size': 16, 'Button': {'font_size': 14}}
    output = REPO / 'outputs/genie_simscene_20261106/ui'
    output.mkdir(parents=True, exist_ok=True)
    controls = {}
    editor = {'names': [], 'selector': None}

    def show_position(*_):
        preview = getattr(executor, '_simscene_ui_preview', {})
        if not editor['names'] or editor['selector'] is None:
            return
        i = editor['selector'].model.get_item_value_model().get_value_as_int()
        if not 0 <= i < len(editor['names']):
            return
        obj = preview.get('object_specs', {}).get(editor['names'][i], {})
        for widget, value in zip(position, obj.get('position', [0., 0., 0.])):
            widget.model.set_value(value)

    def refresh_objects():
        preview = getattr(executor, '_simscene_ui_preview', {})
        editor['names'] = list(preview.get('object_specs', {}))
        object_frame.clear()
        with object_frame:
            editor['selector'] = ui.ComboBox(0, *(editor['names'] or ['尚未加载物体']))
        editor['selector'].model.add_item_changed_fn(show_position)
        show_position()

    def launch(operation):
        process = getattr(executor, '_simscene_ui_process', None)
        if process is not None and process.poll() is None:
            return
        try:
            name = scene_id.model.get_value_as_string().strip()
            arguments = []
            if operation == 'save-genie':
                plan = getattr(executor, '_genie_generated_plan', None)
                if not plan or not Path(plan).is_file():
                    raise ValueError('请先通过 Genie 生成背景，或选择已有 SimScene 方案')
                arguments = ['--plan', plan, '--scene-id', name]
            elif operation == 'search':
                query = search.model.get_value_as_string().strip()
                if not query:
                    raise ValueError('请填写资产检索词')
                arguments = [query]
            else:
                if not name:
                    raise ValueError('请填写 SimScene 方案名称')
                arguments = ['--scene-id', name]
                if operation in ('apply', 'remove', 'move-object'):
                    preview = getattr(executor, '_simscene_ui_preview', {})
                    if preview.get('scene_id') != name or not preview.get('expected_session'):
                        raise ValueError('请先读取并预览当前方案')
                    if operation == 'move-object':
                        if not editor['names']:
                            raise ValueError('没有可编辑的物体')
                        i = editor['selector'].model.get_item_value_model().get_value_as_int()
                        arguments += ['--revision', str(preview['revision']), '--object-id', editor['names'][i],
                                      '--position-json', json.dumps([w.model.get_value_as_float() for w in position])]
                    else:
                        arguments += ['--expected-stage', preview['expected_stage'],
                                      '--expected-session', preview['expected_session']]
                    if operation == 'apply':
                        arguments += ['--revision', str(preview['revision'])]
            path = output / (operation + '_' + str(time.time_ns()) + '.json')
            path.write_text(json.dumps({'running': True, 'message': '正在处理 SimScene 请求'}, ensure_ascii=False))
            command = [controller_python(), str(REPO / 'scripts/simscene_bridge.py'),
                       '--status-file', str(path), operation, *arguments]
            with (output / 'commands.log').open('ab') as log:
                process = subprocess.Popen(command, stdout=log, stderr=log, env=clean_environment())
            executor._simscene_ui_process = process
            executor._simscene_ui_status = path
            executor._simscene_ui_seen = None
            status.text = '正在处理：' + {'save-genie': '保存 Genie 场景方案', 'preview': '读取与测量方案',
                'apply': '应用到当前会话', 'remove': '移除已应用背景', 'search': '检索 SimScene 资源',
                'move-object': '保存物体位置的新版本'}[operation]
        except (OSError, ValueError, RuntimeError) as error:
            status.text = str(error)

    with window.frame:
        with ui.ScrollingFrame():
            with ui.VStack(spacing=5, height=0):
                ui.Label('Genie 生成资产组合，SimScene 管理与编辑场景方案', height=30)
                ui.Label('将生成结果拆为独立物体，保存版本和来源；之后沿用采集面板的 SimScene 背景随机化。', height=46, word_wrap=True)
                with ui.HStack(height=30):
                    ui.Label('方案名称', width=90)
                    scene_id = ui.StringField()
                    prior = getattr(executor, '_simscene_ui_preview', {})
                    scene_id.model.set_value(prior.get('scene_id', ''))
                ui.Label('保存新方案时可留空自动命名；已有名称用于读取与预览。', height=36, word_wrap=True)
                with ui.HStack(height=34):
                    controls['save'] = ui.Button('Genie 结果存入 SimScene', clicked_fn=lambda: launch('save-genie'))
                    controls['preview'] = ui.Button('读取并预览方案', clicked_fn=lambda: launch('preview'))
                with ui.HStack(height=34):
                    controls['apply'] = ui.Button('应用 SimScene 方案', clicked_fn=lambda: launch('apply'))
                    controls['remove'] = ui.Button('移除该方案背景', clicked_fn=lambda: launch('remove'))
                ui.Label('应用/移除需要暂停且无动作。修改已应用方案后，先移除旧版本，再应用新版本。', height=44, word_wrap=True)
                summary = ui.Label('尚未预览方案', height=55, word_wrap=True)
                with ui.HStack(height=30):
                    ui.Label('编辑物体', width=90)
                    object_frame = ui.Frame()
                with ui.HStack(height=30):
                    ui.Label('世界位置（米）', width=110)
                    position = [ui.FloatField() for _ in range(3)]
                controls['move'] = ui.Button('保存物体位置（仅更新方案）', height=32,
                                             clicked_fn=lambda: launch('move-object'))
                ui.Separator(height=8)
                with ui.HStack(height=30):
                    ui.Label('资源检索', width=90)
                    search = ui.StringField()
                    search.model.set_value('industrial cabinet')
                controls['search'] = ui.Button('检索 SimScene 资源（仅元数据）', height=32, clicked_fn=lambda: launch('search'))
                ui.Label('结果保存到本地供选取；不自动下载或把搜索结果当作已适配机构。', height=42, word_wrap=True)
                status = ui.Label('先生成 Genie 背景并存入 SimScene，或输入已有方案名称。', height=85, word_wrap=True)
                result_path = ui.Label('', height=60, word_wrap=True)
                if prior.get('object_specs'):
                    summary.text = '方案 {}，版本 {}，物体 {} 件'.format(
                        prior['scene_id'], prior['revision'], len(prior['object_specs']))
                    status.text = '已有预览方案；可编辑物体位置，或在暂停状态应用/移除背景。'
    executor._simscene_window = window
    executor._simscene_controls = {**controls, 'scene_id': scene_id, 'query': search,
                                   'status': status, 'summary': summary, 'position': position, 'editor': editor}
    refresh_objects()

    def update(event):
        process = getattr(executor, '_simscene_ui_process', None)
        pending = process is not None and process.poll() is None
        for control in controls.values():
            control.enabled = not pending
        path = getattr(executor, '_simscene_ui_status', None)
        if not path or path == getattr(executor, '_simscene_ui_seen', None):
            return
        try:
            state = json.loads(path.read_text())
            if state.get('running'):
                if not pending:
                    executor._simscene_ui_seen = path
                    status.text = '请求进程已退出，请检查 commands.log'
                return
            executor._simscene_ui_seen = path
            result_path.text = str(path)
            if not state.get('ok'):
                status.text = '操作未完成：' + state.get('message', '请检查记录')
                return
            operation, result = state['operation'], state['result']
            if operation in ('save-genie', 'preview', 'move-object'):
                executor._simscene_ui_preview = result
                scene_id.model.set_value(result['scene_id'])
                summary.text = '方案 {}，版本 {}，物体 {} 件'.format(result['scene_id'], result['revision'], len(result['object_specs']))
                status.text = '方案已保存并测量；暂停后可应用，也可通过 SimScene 的版本化编辑接口修改。'
                if operation == 'move-object':
                    status.text = '新位置已保存为新版本；当前场景未移动。移除旧背景后可应用新版本。'
                refresh_objects()
            elif operation == 'apply':
                status.text = '已应用 SimScene 背景；采集面板的背景来源已切换为 SimScene。'
            elif operation == 'remove':
                status.text = '已移除所选背景；机器人保持暂停。'
            else:
                hits = result.get('hits') or []
                status.text = '检索得到 {} 条候选元数据；完整结果见下方文件。'.format(len(hits))
        except (OSError, ValueError, KeyError):
            pass
    executor._simscene_ui_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(update)
