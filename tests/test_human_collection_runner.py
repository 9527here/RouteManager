"""动作完成、取消和采集生命周期的离线契约。"""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from human_collection_runner import HumanCollectionRunner


class FakeRecorder:
    def __init__(self, executor, output, action_id, **kwargs):
        self.output = output
        self.ended = []

    def start(self, metadata=None):
        self.metadata = metadata
        self.output.mkdir()

    def finish(self, status, result=None):
        self.ended.append((status, result))
        return {'status': status}


class HumanRunnerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.station = SimpleNamespace(output=self.root, _robot_busy=False,
                                       _approach_busy=lambda: False, queue=[], _legacy_job=None)
        self.executor = SimpleNamespace(_workcell_mode='bench', _base_cmd=None,
                                        _workcell_stop_epoch=0, _l3_station=self.station)
        self.runner = HumanCollectionRunner(self.executor, self.root / 'episodes', self.root,
                                            recorder_factory=FakeRecorder)

    def tearDown(self):
        self.temp.cleanup()

    def test_mode_mismatch_rejects_before_recording_and_motion(self):
        with patch('workcell_plugin.run_verified_human') as action:
            with self.assertRaisesRegex(RuntimeError, '场景模式'):
                self.runner.run('cabinet_button')
        action.assert_not_called()
        self.assertFalse((self.root / 'episodes').exists())

    def test_synchronous_steps_cannot_finish_before_result(self):
        def action(*args):
            self.assertEqual(self.runner.poll()['status'], 'recording')
            self.assertTrue(self.runner.status()['dispatching'])
            self.assertEqual(self.runner.recorder.metadata['control_source'], 'program')
            self.assertEqual(self.runner.recorder.metadata['instruction'], '阀门1：正转90°')
            return {'success': True, 'wheel_angle': 90}
        with patch('workcell_plugin.run_verified_human', side_effect=action):
            result = self.runner.run('valve_1_positive')
        self.assertEqual(result['status'], 'completed')
        self.assertEqual(result['result']['wheel_angle'], 90)
        self.assertIsNone(self.runner.recorder)

    def test_exception_after_user_stop_preserves_interrupted(self):
        def action(*args):
            self.executor._workcell_stop_epoch += 1
            raise RuntimeError('停止')
        with patch('workcell_plugin.run_verified_human', side_effect=action):
            with self.assertRaises(RuntimeError):
                self.runner.run('valve_1_positive')
        self.assertEqual(self.runner.status()['status'], 'interrupted')

    def test_green_submission_not_success_and_stale_result_is_rejected(self):
        self.executor._workcell_mode = 'mobile'
        result_file = self.root / 'plugin_robot_result.json'
        result_file.write_text(json.dumps({'pass': True}))
        def submit(*args):
            self.station._robot_busy = True
            self.executor._workcell_human_state = {'action_id': 'l3_green', 'status': 'submitted'}
            return self.executor._workcell_human_state
        with patch('workcell_plugin.run_verified_human', side_effect=submit):
            self.assertEqual(self.runner.run('l3_green')['status'], 'recording')
        self.assertEqual(self.runner.poll()['status'], 'recording')
        self.executor._workcell_human_state['status'] = 'completed'
        self.assertEqual(self.runner.poll()['status'], 'failed')

    def test_green_fresh_real_result_completes(self):
        self.executor._workcell_mode = 'mobile'
        def submit(*args):
            self.station._robot_busy = True
            self.executor._workcell_human_state = {'action_id': 'l3_green', 'status': 'submitted'}
            return self.executor._workcell_human_state
        with patch('workcell_plugin.run_verified_human', side_effect=submit):
            self.runner.run('l3_green')
        (self.root / 'plugin_robot_result.json').write_text(json.dumps({'pass': True, 'cycles': [1]}))
        self.executor._workcell_human_state['status'] = 'completed'
        self.assertEqual(self.runner.poll()['status'], 'completed')

    def test_green_submission_failure_without_ui_ends_failed(self):
        self.executor._workcell_mode = 'mobile'
        def submit(*args):
            self.station._robot_busy = True
            self.executor._workcell_human_state = {'action_id': 'l3_green', 'status': 'submitted'}
            return self.executor._workcell_human_state
        with patch('workcell_plugin.run_verified_human', side_effect=submit):
            self.runner.run('l3_green')
        self.station._robot_busy = False
        self.station._status = '人形动作提交失败，服务正忙'
        self.assertEqual(self.runner.poll()['status'], 'failed')

    def test_green_station_stop_is_interrupted_without_epoch_change(self):
        self.executor._workcell_mode = 'mobile'
        def submit(*args):
            self.station._robot_busy = True
            self.executor._workcell_human_state = {'action_id': 'l3_green', 'status': 'submitted'}
            return self.executor._workcell_human_state
        with patch('workcell_plugin.run_verified_human', side_effect=submit):
            self.runner.run('l3_green')
        self.station._robot_busy = False
        self.station._status = '已停止人形动作，手臂保持当前位置'
        self.assertEqual(self.runner.poll()['status'], 'interrupted')

    def test_external_success_requires_actual_positive_feedback(self):
        self.runner.begin_external('valve_1_positive')
        self.assertEqual(self.runner.recorder.metadata['control_source'], 'unknown')
        self.assertEqual(self.runner.recorder.metadata['control_state'], 'unknown')
        with self.assertRaises(ValueError):
            self.runner.finish_external({'success': False}, 'completed')
        self.assertEqual(self.runner.finish_external({'pass': True})['status'], 'completed')

    def test_stop_uses_existing_workstation_without_restart(self):
        self.runner.begin_external('valve_1_positive')
        calls = []
        self.executor._workcell_launch = lambda command: calls.append(command)
        self.runner.request_stop()
        self.assertEqual(calls, ['stop'])
        self.executor._workcell_stop_epoch += 1
        self.assertEqual(self.runner.finish_external({'pass': True})['status'], 'interrupted')


if __name__ == '__main__':
    unittest.main()
