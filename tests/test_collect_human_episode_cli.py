"""客户端协议、单次提交和异步状态判定。"""
import contextlib
import io
import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import collect_human_episode as cli


class ClientTests(unittest.TestCase):
    def test_list_is_offline_and_identifies_nine_actions(self):
        out = io.StringIO()
        with patch.object(cli, 'execute') as request, contextlib.redirect_stdout(out):
            self.assertEqual(cli.main(['list']), 0)
        request.assert_not_called()
        rows = json.loads(out.getvalue())
        self.assertEqual(len(rows), 9)
        self.assertIn('mode', rows[0])

    def test_run_sends_cameras_and_does_not_claim_submission_success(self):
        response = {'status': 'recording', 'action_id': 'l3_green', 'episode_dir': '/tmp/episode'}
        out, err = io.StringIO(), io.StringIO()
        with patch.object(cli, 'execute', return_value=response) as request, \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = cli.main(['--port', '18800', 'run', 'l3_green', '--output', '/tmp/data',
                             '--camera', '/cam/one', '--camera', '/cam/two', '--sample-period', '0.05'])
        self.assertEqual(code, 0)
        self.assertEqual(request.call_count, 1)
        self.assertEqual(request.call_args.args[:2], (18800, 'collect_verified_human_action'))
        params = request.call_args.args[2]
        self.assertEqual(params['camera_paths'], ['/cam/one', '/cam/two'])
        self.assertEqual(params['output_root'], '/tmp/data')
        self.assertEqual(params['sample_period_s'], 0.05)
        self.assertEqual(json.loads(out.getvalue())['status'], 'recording')
        self.assertIn('仍在执行', err.getvalue())

    def test_async_wait_handles_409_without_resubmitting_action(self):
        initial = {'status': 'recording', 'action_id': 'l3_green', 'episode_dir': '/tmp/e'}
        result = {'status': 'completed', 'action_id': 'l3_green', 'episode_dir': '/tmp/e',
                  'recording': {'recording_status': 'completed'}}
        with patch.object(cli, 'execute', side_effect=[initial, cli.RequestError('busy', 409), result]) as request, \
                patch.object(cli.time, 'sleep'), contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()):
            code = cli.main(['run', 'l3_green', '--wait'])
        self.assertEqual(code, 0)
        self.assertEqual([call.args[1] for call in request.call_args_list],
                         ['collect_verified_human_action', 'human_collection_status', 'human_collection_status'])

    def test_randomization_flags_preserve_selected_scope_and_seed(self):
        with patch.object(cli, 'execute', return_value={'status': 'completed'}) as request, \
                contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(cli.main(['run', 'valve_1_positive', '--randomize-lights', '--seed', '74']), 0)
        self.assertEqual(request.call_args.args[2]['genie'],
                         {'enabled': True, 'seed': 74, 'lights': True, 'layout': False})

    def test_wait_rejects_another_episode(self):
        initial = {'status': 'recording', 'action_id': 'l3_green', 'episode_dir': '/tmp/a'}
        with patch.object(cli, 'execute', return_value={'status': 'completed', 'action_id': 'l3_green',
                                                        'episode_dir': '/tmp/b'}):
            with self.assertRaisesRegex(cli.RequestError, '任务已变化'):
                cli.wait_for_result(18765, initial, 5, .1)

    def test_wait_rejects_same_task_and_dataset_with_new_episode_id(self):
        initial = {'episode_dir':'/dataset', 'episode_id':'first', 'action_id':'l3_green'}
        with patch.object(cli,'execute',return_value=dict(initial,episode_id='second',status='completed')):
            with self.assertRaises(cli.RequestError):
                cli.wait_for_result(18765,initial,5,.01)

    def test_failed_recording_sets_nonzero_exit_even_when_action_completed(self):
        result = {'status': 'completed', 'recording': {'recording_status': 'failed'}}
        with patch.object(cli, 'execute', return_value=result), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(['run', 'valve_1_positive']), 1)

    def test_http_errors_are_reported_without_retrying_motion(self):
        with patch.object(cli, 'execute', side_effect=cli.RequestError('HTTP 409：忙', 409)) as request, \
                contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(cli.main(['run', 'valve_1_positive']), 1)
        self.assertEqual(request.call_count, 1)
        self.assertIn('HTTP 409', err.getvalue())

    def test_http_409_decodes_server_detail(self):
        error = cli.urllib.error.HTTPError('http://127.0.0.1/execute', 409, 'busy', {},
                                           io.BytesIO(b'{"detail":"busy"}'))
        with patch.object(cli.urllib.request, 'urlopen', side_effect=error):
            with self.assertRaises(cli.RequestError) as caught:
                cli.execute(18765, 'human_collection_status')
        self.assertEqual(caught.exception.code, 409)
        self.assertIn('busy', str(caught.exception))


if __name__ == '__main__':
    unittest.main()
