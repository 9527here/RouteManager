"""中文 Genie 设置窗；回调只改普通状态或启动外部进程。"""
import json
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def settings(executor):
    return dict({'enabled': False, 'seed': 42, 'lights': True, 'layout': True},
                **getattr(executor, '_genie_ui_settings', {}))


def open_window(executor):
    import omni.ui as ui
    import omni.kit.app
    existing = getattr(executor, '_genie_window', None)
    if existing:
        existing.visible = True
        return
    window = ui.Window('Genie 与 SimScene 场景及随机化', width=530, height=870)
    window.position_x = 20
    window.position_y = 35
    window.frame.style = {'font_size': 16, 'Button': {'font_size': 14}}
    saved = settings(executor)
    controls = {}
    output = REPO / 'outputs/genie/ui'
    output.mkdir(parents=True, exist_ok=True)

    def save(*_):
        executor._genie_ui_settings = {**settings(executor),
            'enabled': enabled.model.get_value_as_bool(), 'seed': seed.model.get_value_as_int(),
            'lights': lights.model.get_value_as_bool(), 'layout': layout.model.get_value_as_bool()}

    def generate(use_llm):
        save()
        process = getattr(executor, '_genie_generate_process', None)
        if process is not None and process.poll() is None:
            return
        text = prompt.model.get_value_as_string().strip()
        number = count.model.get_value_as_int()
        seed_value = seed.model.get_value_as_int()
        if not text or not 1 <= number <= 6 or not 0 <= seed_value < 2**32:
            status.text = '请填写场景描述；物体数为 1～6，种子为非负整数'
            return
        state_path = output / ('generate_' + str(time.time_ns()) + '.json')
        state_path.write_text(json.dumps({'running': True, 'message': '正在检索并编译 Genie 场景'}, ensure_ascii=False))
        command = [sys.executable, str(REPO / 'scripts/genie_bridge.py'), '--status-file', str(state_path),
                   'generate', '--prompt', text, '--seed', str(seed_value), '--count', str(number)]
        if use_llm:
            command.append('--llm')
        with (output / 'generate.log').open('ab') as log:
            process = subprocess.Popen(command, stdout=log, stderr=log)
        executor._genie_generate_process = process
        executor._genie_generate_status = state_path
        executor._genie_generation_seen = None
        status.text = '正在 Docker 中生成背景，当前机器人控制继续使用 6.2'

    def apply():
        path = getattr(executor, '_genie_generated_plan', None)
        if not path or not Path(path).is_file():
            status.text = '请先生成一个场景'
            return
        executor._workcell_launch('genie_apply', path)
        status.text = '已提交应用请求；需要暂停且没有正在执行的动作'

    def restore():
        executor._workcell_launch('genie_restore')
        status.text = '已提交恢复原场景请求'

    with window.frame:
        with ui.VStack(spacing=6):
            ui.Label('Genie、SimScene 与当前 Isaac Sim 6.2 工作站', height=28)
            from scripts.simscene_ui import open_window as open_simscene
            controls['simscene'] = ui.Button('SimScene 场景方案：保存、预览与应用', height=32,
                                            clicked_fn=lambda: open_simscene(executor))
            ui.Label('复用本机资产索引、布局采样和场景 DSL。生成的是已有资产的背景组合。', height=42, word_wrap=True)
            ui.Label('背景描述（包含物体名称）', height=24)
            prompt = ui.StringField(multiline=True, height=65)
            prompt.model.set_value('工位背景：纸箱、饮料瓶和工具')
            with ui.HStack(height=30):
                ui.Label('物体数', width=65)
                count = ui.IntField(width=65)
                count.model.set_value(3)
                ui.Label('随机种子', width=90)
                seed = ui.IntField()
                seed.model.set_value(saved['seed'])
            with ui.HStack(height=35):
                controls['keyword'] = ui.Button('按资产关键词生成', clicked_fn=lambda: generate(False))
                controls['llm'] = ui.Button('Codex 选择物体并生成', clicked_fn=lambda: generate(True))
            ui.Label('Codex 沿用本机 CLI 登录，通过在线模型选择物体；无需另填 API 密钥。', height=42, word_wrap=True)
            with ui.HStack(height=35):
                controls['apply'] = ui.Button('应用到当前场景', clicked_fn=apply)
                controls['restore'] = ui.Button('恢复原场景', clicked_fn=restore)
            ui.Separator(height=8)
            with ui.HStack(height=30):
                enabled = ui.CheckBox(width=24)
                enabled.model.set_value(saved['enabled'])
                ui.Label('开始采集时按种子随机化')
            with ui.HStack(height=30):
                lights = ui.CheckBox(width=24)
                lights.model.set_value(saved['lights'])
                ui.Label('已有光源的亮度和色温')
            with ui.HStack(height=30):
                layout = ui.CheckBox(width=24)
                layout.model.set_value(saved['layout'])
                ui.Label('已应用背景物体的位置和朝向')
            for model in (enabled.model, seed.model, lights.model, layout.model):
                model.add_value_changed_fn(save)
            ui.Label('回合内保持不变；重复种子复现同一方案，换种子获得变化。实际参数写入回合元数据。', height=44, word_wrap=True)
            status = ui.Label('请先生成背景，再在暂停状态应用。仅随机光照可不生成背景。', height=65, word_wrap=True)
            path_label = ui.Label('', height=65, word_wrap=True)
            existing_plan = getattr(executor, '_genie_generated_plan', None)
            if existing_plan:
                path_label.text = existing_plan
                status.text = '已有生成方案；可直接应用到暂停的工作站。'
    executor._genie_window = window
    executor._genie_controls = {**controls, 'prompt': prompt, 'count': count, 'seed': seed,
                               'enabled': enabled, 'lights': lights, 'layout': layout, 'status': status}

    def update(event):
        path = getattr(executor, '_genie_generate_status', None)
        process = getattr(executor, '_genie_generate_process', None)
        busy = process is not None and process.poll() is None
        controls['keyword'].enabled = not busy
        controls['llm'].enabled = not busy
        if path and path != getattr(executor, '_genie_generation_seen', None):
            try:
                record = json.loads(path.read_text())
                if record.get('running') is False:
                    executor._genie_generation_seen = path
                    if record.get('ok'):
                        result = record['result']
                        executor._genie_generated_plan = result['plan_path']
                        status.text = '已生成 {} 个背景物体；暂停后点击“应用到当前场景”。'.format(len(result['objects']))
                        path_label.text = result['plan_path']
                    else:
                        status.text = '生成未完成：' + record['message']
                elif not busy:
                    executor._genie_generation_seen = path
                    status.text = '生成进程已退出，请查看 outputs/genie/ui/generate.log'
            except (OSError, ValueError, KeyError):
                pass
    executor._genie_ui_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(update)
