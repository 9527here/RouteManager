"""中文 VR 示教面板；回调只发 HTTP 请求，不进入物理步进。"""
import subprocess
import time
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def open_window(executor):
    import omni.ui as ui
    import omni.kit.app
    old = getattr(executor, '_vr_teaching_window', None)
    if old:
        old.visible = True
        return
    window = ui.Window('VR 双手示教', width=530, height=750)
    window.position_x, window.position_y = 20, 45
    window.frame.style = {'font_size': 16, 'Button': {'font_size': 14}}
    root = ROOT / 'outputs/vr_teaching_20261106/ui'
    root.mkdir(parents=True, exist_ok=True)
    controls = {}
    contact_state = {'options': [{'label': '自由空间（禁止接触物体）', 'body': None}], 'select': None}
    def request(operation):
        process = getattr(executor, '_vr_ui_process', None)
        if process is not None and process.poll() is None:
            return
        path = root / (str(time.time_ns())+'.json')
        path.write_text(json.dumps({'running': True}))
        command = ['/usr/bin/python3', str(ROOT / 'scripts/vr_teaching_client.py'), operation,
                   '--status-file', str(path)]
        if rgb.model.get_value_as_bool():
            command.append('--rgb')
        if operation == 'enable' and contact_state['select'] is not None:
            i = contact_state['select'].model.get_item_value_model().get_value_as_int()
            body = contact_state['options'][i]['body']
            if body:
                command += ['--contact-body', body]
        with (root/'commands.log').open('ab') as log:
            executor._vr_ui_process = subprocess.Popen(command, stdout=log, stderr=log)
        executor._vr_ui_result_path = path
        error.text = '请求已提交'
    with window.frame:
        with ui.ScrollingFrame():
            with ui.VStack(spacing=6,height=0):
                ui.Label('PICO / XRoboToolkit 双臂与夹爪示教', height=30)
                ui.Label('头显连接电脑的 XRoboToolkit PC Service，打开 Tracking / Send。先连接输入，再松开双侧握把并接管。', height=64, word_wrap=True)
                with ui.HStack(height=32):
                    ui.Label('接触范围', width=85)
                    contact_frame = ui.Frame()
                with ui.HStack(height=34):
                    controls['connect'] = ui.Button('连接手柄输入', clicked_fn=lambda: request('connect'))
                    controls['enable'] = ui.Button('对齐朝向并接管', clicked_fn=lambda: request('enable'))
                ui.Label('按住侧握：该侧手臂随手柄平移/转动；食指扳机调节开口。松开侧握保持，B键停止。接合与重连均从当前位置重新锚定。', height=70, word_wrap=True)
                with ui.HStack(height=34):
                    controls['pause'] = ui.Button('停止接管并暂停', clicked_fn=lambda: request('pause'))
                    controls['disconnect'] = ui.Button('断开输入', clicked_fn=lambda: request('disconnect'))
                ui.Separator(height=8)
                with ui.HStack(height=30):
                    rgb = ui.CheckBox(width=24)
                    ui.Label('录制第三人称 RGB（按需启用已有相机）')
                with ui.HStack(height=34):
                    controls['record'] = ui.Button('开始示教录制', clicked_fn=lambda: request('record'))
                    controls['finish'] = ui.Button('结束并保存回合', clicked_fn=lambda: request('finish'))
                    controls['discard'] = ui.Button('丢弃本次录制', clicked_fn=lambda: request('discard'))
                status = ui.Label('输入未连接', height=80, word_wrap=True)
                hands = ui.Label('', height=60, word_wrap=True)
                error = ui.Label('', height=62, word_wrap=True)
                data_path = ui.Label('', height=48, word_wrap=True)
                ui.Label('此入口只控制双臂/夹爪；底盘走位使用原工作站。录制保存原始手柄、关节、目标与时间，任务结果默认未标注。', height=66, word_wrap=True)
    executor._vr_teaching_window = window
    executor._vr_teaching_controls = {**controls, 'rgb': rgb, 'status': status, 'error': error}
    def update(event):
        teaching = getattr(executor, '_vr_teaching', None)
        if teaching is None:
            status.text = '输入未连接；当前未接管机器人'
            hands.text = ''
        else:
            state = teaching.status()
            options = state['contact_options']
            if options != contact_state['options'] or contact_state['select'] is None:
                contact_state['options'] = options
                contact_frame.clear()
                with contact_frame:
                    contact_state['select'] = ui.ComboBox(0, *[item['label'] for item in options])
            if contact_state['select'] is not None:
                contact_state['select'].enabled = not state['enabled']
            age = state['input']['source_age_s']
            prefix = '测试输入（非真实头显）\n' if state['source'] and state['source'] != 'xrobotoolkit_sdk' else ''
            status.text = prefix+state['message']+'\n输入 {} 帧，头显数据{}，源帧龄 {}'.format(
                state['input']['frames'], '新鲜' if state['input_ready'] else '未就绪',
                '{:.3f} 秒'.format(age) if age is not None else '未知')
            if state['source_process_exit'] is not None:
                status.text = 'SDK输入进程已退出，请查看 '+state['output']+'/sdk.log'
            hands.text = '\n'.join(('左' if side=='left' else '右')+'手：有效={}，侧握={:.2f}，扳机={:.2f}'.format(
                c['valid'], c['grip'], c['trigger']) for side,c in state['controllers'].items())
            if state['recording']:
                hands.text += '\n正在录制 {} 帧'.format(teaching.recorder.count)
                data_path.text = str(teaching.episode)
            elif state.get('last_recording'):
                data_path.text = state['last_recording'].get('episode_path') or state['last_recording']['episode_dir']
        path = getattr(executor, '_vr_ui_result_path', None)
        if path:
            try:
                result = json.loads(path.read_text())
                if not result.get('running'):
                    error.text = '操作完成' if result.get('ok') else result.get('message', '操作未完成')
            except (OSError, ValueError):
                pass
    executor._vr_teaching_subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(update)
