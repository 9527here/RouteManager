"""数采界面只提交意图，停止、场景和采集结果必须使用真实状态。"""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from human_collection_ui import collection_view, run_collection
import workcell_plugin


class CollectionUiTest(unittest.TestCase):
    def setUp(self):
        self.calls = []
        self.e = SimpleNamespace(_workcell_mode='bench', _workcell_stop_epoch=0,
                                 _base_cmd=None, _workcell_human_executing=False,
                                 _cameras={}, _l3_station=None)
        self.e.collect_verified_human_action = lambda *a, **kw: self.calls.append((a, kw)) or {'status':'recording'}
        self.config = {'action_id':'valve_1_positive', 'rgb':False,
                       'output_root':'/tmp/episodes', 'stop_epoch':0}

    def test_mode_and_stop_are_checked_before_camera_or_motion(self):
        self.e._workcell_mode = 'mobile'
        with self.assertRaisesRegex(RuntimeError, '阀门台架'):
            run_collection(self.e, self.config)
        self.e._workcell_mode = 'bench'
        self.e._workcell_stop_epoch = 1
        with self.assertRaises(InterruptedError):
            run_collection(self.e, self.config)
        self.assertEqual(self.calls, [])

    def test_state_only_collection_does_not_register_a_camera(self):
        result = run_collection(self.e, self.config)
        self.assertEqual(result['status'], 'recording')
        self.assertEqual(self.calls[0][1]['camera_paths'], [])

    def test_camera_warmup_is_bounded_and_restores_paused_state(self):
        frames = [np.zeros((4, 5, 4), dtype=np.uint8), np.full((4, 5, 4), 40, dtype=np.uint8)]
        camera = SimpleNamespace(get_rgba=lambda: frames.pop(0))
        updates = []
        state = {'playing':False}
        self.e.world = SimpleNamespace(is_playing=lambda:state['playing'],
                    play=lambda:state.update(playing=True),pause=lambda:state.update(playing=False))
        self.e.step = lambda render: updates.append(render)
        self.e.register_collection_camera = lambda p: self.e._cameras.update({p:camera})
        self.config['rgb'] = True
        run_collection(self.e, self.config)
        self.assertEqual(len(updates), 2)
        self.assertFalse(state['playing'])
        self.assertEqual(self.calls[0][1]['camera_paths'], ['/OmniverseKit_Persp'])

    def test_stop_during_camera_warmup_never_starts_motion(self):
        self.e.register_collection_camera = lambda p: self.e._cameras.update({p:SimpleNamespace(get_rgba=lambda:None)})
        state = {'playing':False}
        self.e.world = SimpleNamespace(is_playing=lambda:state['playing'],
                    play=lambda:state.update(playing=True),pause=lambda:state.update(playing=False))
        self.e.step = lambda render: setattr(self.e, '_workcell_stop_epoch', 1)
        self.config['rgb'] = True
        with self.assertRaises(InterruptedError):
            run_collection(self.e, self.config)
        self.assertEqual(self.calls, [])
        self.assertFalse(state['playing'])

    def test_status_does_not_treat_failed_recording_as_success(self):
        result = {'status':'completed','episode_dir':'/tmp/x','recording':{'action_success':True,
                  'recording_status':'failed','errors':['相机没有图像']}}
        self.e._human_collection_runner = SimpleNamespace(status=lambda:result, recorder=None)
        self.assertIn('采集未完成', collection_view(self.e)['text'])
        result['recording'].update(recording_status='completed', sample_count=12, image_count=12)
        self.assertIn('采集完成', collection_view(self.e)['text'])
        result['status'] = 'interrupted'
        result['recording'].update(recording_status='failed', errors=['未采集到状态样本'])
        self.assertIn('未采集到状态样本', collection_view(self.e)['text'])

    def test_stop_during_valve_preparation_never_reaches_valve_motion(self):
        with tempfile.TemporaryDirectory() as tmp:
            class World:
                def get_physics_dt(self): return 1/240
                def get_rendering_dt(self): return 1/240
                def play(self): pass
                def pause(self): pass
            self.e.world = World()
            self.e.step = lambda: setattr(self.e, '_workcell_stop_epoch', 1)
            fake_runtime = SimpleNamespace(run=lambda **kw: self.fail('不能继续阀门动作'))
            fake_feedback = SimpleNamespace(capture=lambda *a: self.fail('不能继续读取阀门'))
            with patch.dict(sys.modules, {'valve_runtime':fake_runtime,'valve_feedback':fake_feedback}):
                with self.assertRaises(InterruptedError):
                    workcell_plugin.action(self.e, tmp, 'valve')


if __name__ == '__main__':
    unittest.main()
