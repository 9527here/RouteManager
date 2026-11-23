"""批采进度独立于桌面物理回调；启动、停止和异常不能静默。"""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from l3_action_plugin import ChineseActionsMixin


class Station(ChineseActionsMixin):
    def __init__(self, output):
        # 不提供world/runtime；轮询不得依赖物理对象或完整机构界面刷新。
        self.executor = SimpleNamespace()
        self._ensure_actions()
        self._collect_output = Path(output)
        self._collect_label = SimpleNamespace(text='')
        self._collect_progress_label = SimpleNamespace(text='')
        self._collect_widgets = [SimpleNamespace(enabled=True)]
        self._collect_stop_widget = SimpleNamespace(enabled=False)
        self._collect_progress_stop = SimpleNamespace(enabled=False)
        self._collect_progress_bar = SimpleNamespace(model=Mock())
        self._collect_process = Mock(pid=123)
        self._collect_process.poll.return_value = None


class CollectionProgress(unittest.TestCase):
    def test_paused_desktop_progress_uses_only_process_and_disk(self):
        with tempfile.TemporaryDirectory() as directory:
            station = Station(directory)
            (Path(directory)/'progress.json').write_text(json.dumps({
                'status':'running', 'completed_episodes':12, 'total_episodes':80,
                'message':'正在采集第13–16回合'}))
            station._poll_collection()
            self.assertIn('12/80', station._collect_label.text)
            self.assertEqual(station._collect_label.text, station._collect_progress_label.text)
            station._collect_progress_bar.model.set_value.assert_called_once_with(.15)
            self.assertFalse(station._collect_widgets[0].enabled)
            self.assertTrue(station._collect_progress_stop.enabled)

    def test_completion_closes_log_and_enables_next_batch(self):
        with tempfile.TemporaryDirectory() as directory:
            station = Station(directory)
            station._collect_process.poll.return_value = 0
            log = station._collect_log = Mock()
            (Path(directory)/'progress.json').write_text(json.dumps({
                'status':'completed', 'completed_episodes':80, 'total_episodes':80}))
            station._poll_collection()
            self.assertIn('采集完成：80/80', station._collect_progress_label.text)
            self.assertIsNone(station._collect_process)
            log.close.assert_called_once()
            self.assertTrue(station._collect_widgets[0].enabled)
            self.assertFalse(station._collect_progress_stop.enabled)

    def test_stop_request_is_not_overwritten_by_running_progress(self):
        with tempfile.TemporaryDirectory() as directory:
            station = Station(directory)
            station._collect_stop_requested = True
            (Path(directory)/'progress.json').write_text(json.dumps({'status':'running'}))
            station._poll_collection()
            self.assertIn('已请求停止', station._collect_progress_label.text)

    def test_early_launch_failure_is_visible_without_progress_file(self):
        with tempfile.TemporaryDirectory() as directory:
            station = Station(directory)
            station._collect_process.poll.return_value = 1
            station._poll_collection()
            self.assertIn('异常退出（代码 1）', station._collect_progress_label.text)
            self.assertIn('launcher.log', station._collect_progress_label.text)
            self.assertIsNone(station._collect_process)

    def test_duplicate_start_opens_progress_without_launching_again(self):
        with tempfile.TemporaryDirectory() as directory:
            station = Station(directory)
            station._show_collection_progress = Mock()
            with patch('subprocess.Popen') as spawn:
                station.start_collection()
            spawn.assert_not_called()
            station._show_collection_progress.assert_called_once()


if __name__ == '__main__':
    unittest.main()
