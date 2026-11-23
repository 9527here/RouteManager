"""一次已验证人形动作的数据采集；由已有仿真主线程调用。

采样接入由调用方负责，不能在这里重新启动模拟器或嵌套推进物理。
"""
import json
import time
import uuid
from pathlib import Path

try:
    from .verified_human_actions import resolve
except ImportError:
    from verified_human_actions import resolve


class HumanCollectionRunner:
    """管理单次采集。同步动作执行期间，poll 不会提前结束录制。"""

    def __init__(self, executor, output_root, workcell_output, recorder_factory=None):
        self.executor = executor
        self.output_root = Path(output_root)
        self.workcell_output = Path(workcell_output)
        if recorder_factory is None:
            try:
                from .human_episode_recorder import HumanEpisodeRecorder
            except ImportError:
                from human_episode_recorder import HumanEpisodeRecorder
            recorder_factory = HumanEpisodeRecorder
        self.recorder_factory = recorder_factory
        self.recorder = None
        self.action_id = None
        self._dispatching = False
        self._external = False
        self._stop_epoch = 0
        self._result_before = None
        self._terminal = None

    def status(self):
        if self.recorder is None:
            return self._terminal or {'status': 'idle'}
        return {'status': 'recording', 'action_id': self.action_id,
                'dispatching': self._dispatching, 'external': self._external,
                'episode_dir': str(self.output_root), 'episode_id': self.episode_dir.name}

    def _prepare(self, action_id, camera_paths, sample_period_s, external, genie=None):
        if self.recorder is not None:
            raise RuntimeError('已有采集任务，请先等待完成或停止')
        row = resolve(action_id)
        if getattr(getattr(self.executor, '_vr_teaching', None), 'enabled', False):
            raise RuntimeError('VR 示教正在接管，请先停止示教再执行自动采集')
        if getattr(self.executor, '_workcell_mode', None) != row['mode']:
            raise RuntimeError('当前场景模式与动作不匹配：需要 ' + row['mode'])
        if getattr(self.executor, '_workcell_human_executing', False):
            raise RuntimeError('已有工作站人形动作正在执行')
        if getattr(self.executor, '_base_cmd', None) is not None:
            raise RuntimeError('底盘正在移动或刹停，请先等待')
        station = getattr(self.executor, '_l3_station', None)
        if station is not None:
            approach = getattr(station, '_approach_busy', None)
            if (getattr(station, '_robot_busy', False) or getattr(station, 'queue', None)
                    or getattr(station, '_legacy_job', None)
                    or (callable(approach) and approach())):
                raise RuntimeError('当前动作尚未完成，请先等待或停止')
        self.output_root.mkdir(parents=True, exist_ok=True)
        self.episode_dir = self.output_root / (time.strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:12])
        recorder = self.recorder_factory(self.executor, self.episode_dir, action_id,
                                         camera_paths=tuple(camera_paths), sample_period_s=sample_period_s)
        metadata = {'action': row, 'instruction': row['title'], 'execution_mode': 'robot_contact',
                    'arms': ['right_arm'], 'scene_mode': row['mode'],
                    'control_source': 'unknown' if external else 'program',
                    'control_state': 'unknown' if external else 'active'}
        if genie and genie.get('enabled'):
            if 'background_source' in genie:
                from scripts.collection_randomization import prepare_episode
                metadata['genie'] = prepare_episode(self.executor, genie)
            else:
                try:
                    from .genie_runtime import prepare_episode
                except ImportError:
                    from genie_runtime import prepare_episode
                metadata['genie'] = prepare_episode(self.executor, genie['seed'],
                    randomize_lights=genie.get('lights', True), randomize_layout=genie.get('layout', True))
        elif genie and 'background_source' in genie:
            from scripts.collection_randomization import current_metadata
            metadata['genie'] = current_metadata(self.executor, camera_path=genie.get('camera_path'))
        elif getattr(self.executor, '_genie_integration', None):
            try:
                from .genie_runtime import episode_metadata
            except ImportError:
                from genie_runtime import episode_metadata
            metadata['genie'] = episode_metadata(self.executor)
        if getattr(self.executor, '_simscene_attached', None):
            from scripts.simscene_live import episode_metadata
            metadata['simscene'] = episode_metadata(self.executor)
        recorder.start(metadata=metadata)
        self.recorder = recorder
        self.action_id = action_id
        self._external = external
        self._terminal = None
        self._stop_epoch = getattr(self.executor, '_workcell_stop_epoch', 0)
        self._result_before = self._green_result_signature()
        observer = getattr(getattr(self.executor, '_vr_teaching', None), 'recorder', None)
        if observer is not None:
            observer.control(metadata['control_source'], metadata['control_state'])
        return row

    def _green_result_path(self):
        station = getattr(self.executor, '_l3_station', None)
        output = getattr(station, 'output', None)
        return Path(output) / 'plugin_robot_result.json' if output is not None else None

    def _green_result_signature(self):
        path = self._green_result_path()
        try:
            stat = path.stat()
            return stat.st_mtime_ns, stat.st_size
        except (AttributeError, FileNotFoundError):
            return None

    def _green_result(self):
        path = self._green_result_path()
        signature = self._green_result_signature()
        if signature is None or signature == self._result_before:
            return None
        try:
            result = json.loads(path.read_text())
        except (OSError, ValueError):
            return None
        return result if isinstance(result, dict) else None

    def _stopped(self):
        return getattr(self.executor, '_workcell_stop_epoch', 0) != self._stop_epoch

    def observe_stop(self):
        if self.recorder is not None and self._stopped():
            source = 'unknown' if self._external else 'program'
            self.recorder.control(source, 'stopped')
            observer = getattr(getattr(self.executor, '_vr_teaching', None), 'recorder', None)
            if observer is not None:
                observer.control(source, 'stopped')

    def _finish(self, status, result):
        recorder = self.recorder
        if recorder is None:
            return self.status()
        observer = getattr(getattr(self.executor, '_vr_teaching', None), 'recorder', None)
        if observer is not None:
            observer.control('unknown' if self._external else 'program', 'failed' if status=='failed' else 'stopped')
        try:
            summary = recorder.finish(status, result=result)
        finally:
            self.recorder = None
            self._dispatching = False
            self._external = False
        self._terminal = {'status': status, 'action_id': self.action_id,
                          'episode_dir': str(self.output_root), 'episode_id': self.episode_dir.name,
                          'episode_path': summary.get('episode_path'), 'result': result,
                          'recording': summary}
        return self._terminal

    def run(self, action_id, camera_paths=(), sample_period_s=1/30, genie=None):
        """执行一次目录中已有动作。green 为异步，需逐主循环调用 poll。"""
        row = self._prepare(action_id, camera_paths, sample_period_s, False, genie)
        self._dispatching = True
        try:
            try:
                from .workcell_plugin import run_verified_human
            except ImportError:
                from workcell_plugin import run_verified_human
            result = run_verified_human(self.executor, self.workcell_output, action_id)
        except Exception as error:
            status = 'interrupted' if self._stopped() or isinstance(error, InterruptedError) else 'failed'
            self._finish(status, {'pass': False, 'error': str(error)})
            raise
        finally:
            self._dispatching = False
        if self._stopped():
            return self._finish('interrupted', {'pass': False, 'error': '用户停止'})
        if row['executor'] == 'l3_green':
            if not isinstance(result, dict) or result.get('status') != 'submitted':
                return self._finish('failed', {'pass': False, 'error': '绿色按钮未提交'})
            return self.status()
        ok = isinstance(result, dict) and (result.get('pass') is True or result.get('success') is True)
        return self._finish('completed' if ok else 'failed', result if isinstance(result, dict) else {'pass': False})

    def begin_external(self, action_id, camera_paths=(), sample_period_s=1/30):
        """开始一次由外部界面执行的动作；调用方负责回传真实结果。"""
        self._prepare(action_id, camera_paths, sample_period_s, True)
        return self.status()

    def finish_external(self, result, status=None):
        if self.recorder is None or not self._external:
            raise RuntimeError('没有等待外部结果的采集')
        if self._stopped():
            status = 'interrupted'
        elif status is None:
            ok = isinstance(result, dict) and (result.get('pass') is True or result.get('success') is True)
            status = 'completed' if ok else 'failed'
        if status not in ('completed', 'failed', 'interrupted'):
            raise ValueError('无效结束状态')
        if status == 'completed' and not (isinstance(result, dict) and
                (result.get('pass') is True or result.get('success') is True)):
            raise ValueError('成功状态需要实际动作通过反馈')
        return self._finish(status, result)

    def poll(self):
        """仿真主循环调用；绿按钮必须有本次结果文件和终态才结束。"""
        if self.recorder is None or self._dispatching or self._external:
            return self.status()
        station = getattr(self.executor, '_l3_station', None)
        state = getattr(self.executor, '_workcell_human_state', None) or {}
        if state.get('action_id') != self.action_id:
            return self.status()
        terminal = state.get('status')
        # 走位取消或 HTTP 提交失败可能没有进入 run_robot 的 finally。
        # 此时原 UI 根据 busy 和站点反馈补终态；无 UI 的调用方也必须收尾。
        if terminal == 'submitted' and station is not None:
            approach = getattr(station, '_approach_busy', None)
            busy = bool(getattr(station, '_robot_busy', False) or
                        (callable(approach) and approach()))
            if not busy:
                message = str(getattr(station, '_status', ''))
                terminal = 'completed' if message.startswith('完成：') else 'failed'
                state = dict(state, message=message)
        if terminal not in ('completed', 'failed'):
            return self.status()
        result = self._green_result()
        message = str(state.get('message', ''))
        if self._stopped() or message.startswith('已停止') or '用户停止' in message:
            return self._finish('interrupted', result or {'pass': False, 'error': '用户停止'})
        if terminal == 'completed' and result is not None and result.get('pass') is True:
            return self._finish('completed', result)
        return self._finish('failed', result or {'pass': False, 'error': state.get('message', '缺少本次实际反馈')})

    def request_stop(self):
        """只请求已有停止逻辑；采集等待动作确实退出后才结束。"""
        if self.recorder is None:
            return self.status()
        launch = getattr(self.executor, '_workcell_launch', None)
        if not callable(launch):
            raise RuntimeError('工作站停止接口不可用，请使用已有界面停止')
        launch('stop')
        if hasattr(self.recorder, 'control'):
            self.recorder.control('unknown' if self._external else 'program', 'stopped')
        return self.status()
