"""人形真实接触批采入口；复用监看/进度窗口，不操作桌面World。"""
import datetime
import os
from pathlib import Path
import subprocess

from scripts.l3_action_plugin import ChineseActionsMixin

REPO=Path(__file__).resolve().parents[1]


class HumanoidValveBatchUI(ChineseActionsMixin):
    def __init__(self,executor):
        self.executor=executor
        self._collect_progress_title='Isaac Lab 人形阀门采集进度'
        self._collect_preview_title='Isaac Lab 人形阀门实时画面'
        self._ensure_actions()

    def _ensure_actions(self):
        # 仅共享批采文件/窗口逻辑；不触碰旧工位的碰撞守卫或机器人控制状态。
        for name,value in {'_collect_process':None,'_collect_log':None,'_collect_output':None,
            '_collect_status':'未开始人形阀门批采','_collect_poll_at':0.,'_collect_widgets':[]}.items():
            if not hasattr(self,name):setattr(self,name,value)

    def _refresh_actions(self):self._refresh_collection_widgets()

    def _hold_desktop_viewport(self):
        if not self._collect_pause_viewport_model.get_value_as_bool():return
        from scripts.valve_runtime import _competing_controllers
        try:_competing_controllers(self.executor)
        except RuntimeError:return
        from omni.kit.viewport.utility import get_active_viewport
        viewport=get_active_viewport()
        if viewport is not None:
            self._desktop_viewport_saved=(viewport,bool(viewport.updates_enabled))
            viewport.updates_enabled=False

    def _restore_desktop_viewport(self):
        saved=getattr(self,'_desktop_viewport_saved',None)
        if saved is not None:
            viewport,enabled=saved;viewport.updates_enabled=enabled;self._desktop_viewport_saved=None

    def _poll_collection(self):
        had_process=self._collect_process is not None
        super()._poll_collection()
        if had_process and self._collect_process is None:self._restore_desktop_viewport()

    def _defer_ui(self,callback,label=None):
        # 这些按钮只启动进程或写STOP文件；仿真操作均在Lab子进程主线程执行。
        return callback

    def _install_collection_updates(self):
        import omni.kit.app
        import weakref
        previous=getattr(self,'_collect_update_subscription',None)
        if previous is not None:previous.unsubscribe()
        owner=weakref.ref(self)
        def update(event):
            panel=owner()
            if panel is None:return
            if getattr(panel.executor,'_humanoid_valve_batch',None) is not panel:
                panel._collect_update_subscription.unsubscribe();panel._collect_update_subscription=None
                return
            panel._poll_collection();panel._poll_collection_preview()
        self._collect_update_subscription=omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            update,name='人形阀门批采进度与实时画面')

    def start_collection(self):
        if self._collect_process is not None and self._collect_process.poll() is None:
            self._show_collection_progress();return
        try:
            legacy=getattr(self.executor,'_l3_station',None)
            process=getattr(legacy,'_collect_process',None)
            if process is not None and process.poll() is None:
                raise RuntimeError('机构批采仍在运行，请先停止或等待结束')
            parent=Path(self._collect_output_model.get_value_as_string()).expanduser()
            if not parent.is_absolute():parent=REPO/parent
            output=parent/datetime.datetime.now().strftime('人形阀门_%Y%m%d_%H%M%S_%f')
            output.mkdir(parents=True,exist_ok=False)
            command=['bash',str(REPO/'scripts/collect_humanoid_valve_isaaclab.sh'),
                '--num-envs','4','--episodes','1','--output',str(output)]
            gpu_model=getattr(self,'_collect_gpu_model',None)
            gpu=gpu_model is not None and gpu_model.get_value_as_bool()
            command+=['--device','cuda:0' if gpu else 'cpu','--controller','gpu' if gpu else 'cpu']
            seed=getattr(self,'_collect_seed_model',None)
            command+=['--seed',str(seed.get_value_as_int() if seed is not None else 20261110)]
            randomize=getattr(self,'_collect_randomize_model',None)
            if randomize is not None and not randomize.get_value_as_bool():command.append('--no-randomize-visuals')
            if self._collect_rgb_model.get_value_as_bool():command.append('--rgb')
            if self._collect_preview_model.get_value_as_bool():command.append('--preview')
            environment=os.environ.copy()
            for name in ('DISPLAY','PYTHONPATH','LD_LIBRARY_PATH','VIRTUAL_ENV'):environment.pop(name,None)
            log=(output/'launcher.log').open('w')
            if hasattr(self,'_collect_pause_viewport_model'):self._hold_desktop_viewport()
            try:process=subprocess.Popen(command,cwd=str(REPO),env=environment,stdout=log,
                stderr=subprocess.STDOUT,start_new_session=True)
            except Exception:log.close();self._restore_desktop_viewport();raise
            self._collect_process,self._collect_log,self._collect_output=process,log,output
            self._collect_poll_at=0.;self._collect_stop_requested=False;self._collect_preview_signature=None
            if getattr(self,'_collect_preview_provider',None) is not None:
                self._collect_preview_provider.set_bytes_data([26,29,33,255],[1,1],strict=True)
            self._collect_status=f'正在准备4套人形机器人与阀门；PID {process.pid}\n输出：{output}'
        except Exception as error:self._collect_status='人形批采未启动：'+str(error)
        self._show_collection_progress()
        if self._collect_preview_model.get_value_as_bool():
            legacy=getattr(self.executor,'_l3_station',None)
            for name in ('_collect_preview_window','_collect_progress_window'):
                window=getattr(legacy,name,None)
                if window:window.visible=False
            self._show_collection_preview()
        self._refresh_actions()

    def show(self):
        import omni.ui as ui
        window=getattr(self,'window',None)
        if window is not None:
            window.visible=True;window.set_active(True);return
        self.window=ui.Window('Isaac Lab 人形阀门真实接触采集',width=690,height=565)
        self.window.frame.style={'font_size':16}
        with self.window.frame:
            with ui.VStack(spacing=8):
                ui.Label('1个Isaac Lab进程、4个隔离环境，共享物理时钟；每套都有完整机器人和阀门',height=38,word_wrap=True)
                ui.Label('固定台架，正转90°；全开下降→夹稳→真实接触转动→松爪脱离→退出',height=38,word_wrap=True)
                with ui.HStack(height=30):
                    gpu=ui.CheckBox(width=24);gpu.model.set_value(False);self._collect_gpu_model=gpu.model
                    ui.Label('GPU物理＋GPU批量控制（不勾选使用CPU；按本机效率选择）')
                with ui.HStack(height=30):
                    pause=ui.CheckBox(width=24);pause.model.set_value(True);self._collect_pause_viewport_model=pause.model
                    ui.Label('采集时暂停原视口渲染，四宫格实时显示；结束自动恢复')
                with ui.HStack(height=30):
                    randomize=ui.CheckBox(width=24);randomize.model.set_value(True)
                    self._collect_randomize_model=randomize.model
                    ui.Label('独立随机背景／地面／顶部灯光（机器人和阀门不变）')
                with ui.HStack(height=30):
                    ui.Label('主种子',width=110)
                    seed=ui.IntField();seed.model.set_value(20261110);self._collect_seed_model=seed.model
                with ui.HStack(height=30):
                    rgb=ui.CheckBox(width=24);rgb.model.set_value(True)
                    self._collect_rgb_model=rgb.model
                    ui.Label('保存训练RGB（状态、目标和接触始终保存）')
                with ui.HStack(height=30):
                    preview=ui.CheckBox(width=24);preview.model.set_value(True)
                    self._collect_preview_model=preview.model
                    ui.Label('显示4环境实时画面')
                with ui.HStack(height=30):
                    ui.Label('输出父目录',width=110)
                    output=ui.StringField();output.model.set_value(str(REPO/'outputs/humanoid_valve_lab/episodes'))
                    self._collect_output_model=output.model
                with ui.HStack(height=36):
                    self._collect_start_widget=ui.Button('开始4环境人形采集',clicked_fn=self.start_collection)
                    self._collect_stop_widget=ui.Button('停止并保存',clicked_fn=self.stop_collection)
                    ui.Button('查看实时画面',clicked_fn=self._show_collection_preview)
                self._collect_widgets=[gpu,pause,rgb,preview,randomize,seed,output,self._collect_start_widget]
                self._collect_label=ui.Label(self._collect_status,height=105,word_wrap=True)
        self._install_collection_updates();self._refresh_actions()


def open_window(executor):
    panel=getattr(executor,'_humanoid_valve_batch',None)
    if panel is None:panel=executor._humanoid_valve_batch=HumanoidValveBatchUI(executor)
    panel.show()
    return panel
