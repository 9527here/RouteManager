"""采集随机化的输入边界、启动顺序及回合种子快照。"""
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from scripts import collection_randomization as dr
from scripts.human_collection_runner import HumanCollectionRunner
from scripts.human_collection_ui import run_collection


class OptionsTests(unittest.TestCase):
    def test_task_indicators_and_robot_lights_are_not_environment_randomization(self):
        from scripts.genie_runtime import _environment_light
        self.assertTrue(_environment_light('/World/PreviewLight'))
        for path in ('/World/L3Station/Controls/button/Lamp', '/World/OperationPanel/Indicator',
                     '/World/PatrolCabinet/SignalLight', '/humanoid/CameraLight',
                     '/World/Cabinet/Indicator', '/World/ValveStation2/Indicator',
                     '/OmniKit_Viewport_LightRig/DistantLight'):
            self.assertFalse(_environment_light(path))

    def test_seed_and_empty_selection_fail_before_capture(self):
        for seed in (True, -1, 2**32, '1.5', 'invalid'):
            with self.assertRaises(ValueError):
                dr.normalize({'seed': seed})
        self.assertEqual(dr.normalize({'seed': '4294967295'})['seed'], 2**32-1)
        with self.assertRaisesRegex(ValueError, '至少选择'):
            dr.normalize({'enabled': True, 'lights': False, 'layout': False})

    def test_auto_source_only_uses_applied_backgrounds(self):
        executor = SimpleNamespace()
        options = dr.normalize({'enabled': True, 'layout': True})
        with self.assertRaisesRegex(ValueError, '没有所选来源'):
            dr.background_source(executor, options)
        executor._simscene_attached = {'test': {'namespace': '/World/SimScene/test'}}
        self.assertEqual(dr.background_source(executor, options), 'simscene')
        executor._genie_integration = {'active': True, 'props': [{}]}
        self.assertEqual(dr.background_source(executor, options), 'genie')
        options['background_source'] = 'simscene'
        self.assertEqual(dr.background_source(executor, options), 'simscene')
        options['layout'] = False
        self.assertEqual(dr.background_source(executor, options), 'none')

    def test_advance_does_not_mutate_submitted_seed_and_wraps(self):
        executor = SimpleNamespace()
        options = dr.normalize({'enabled': True, 'seed': 2**32-1, 'advance_seed': True})
        dr.advance_seed(executor, options)
        self.assertEqual(options['seed'], 2**32-1)
        self.assertEqual(dr.settings(executor)['seed'], 0)
        dr.advance_seed(executor, {'enabled': False, 'advance_seed': True})
        self.assertEqual(dr.settings(executor)['seed'], 0)

    def test_playing_and_missing_background_refuse_before_camera_warmup(self):
        executor = SimpleNamespace(_workcell_mode='bench', _workcell_stop_epoch=0,
            _base_cmd=None, _workcell_human_executing=False, _l3_station=None,
            world=SimpleNamespace(is_playing=lambda: True))
        config = {'action_id': 'valve_1_positive', 'stop_epoch': 0, 'rgb': True,
                  'output_root': '/tmp/unused', 'genie': dr.normalize({'enabled': True})}
        with self.assertRaisesRegex(RuntimeError, '暂停'):
            run_collection(executor, config)
        executor.world.is_playing = lambda: False
        config['genie']['layout'] = True
        with self.assertRaisesRegex(ValueError, '背景'):
            run_collection(executor, config)

    def test_seed_options_are_saved_before_motion_and_failure_blocks_motion(self):
        events = []
        class Recorder:
            def __init__(self, *args, **kwargs): pass
            def start(self, metadata): events.append(('record', metadata))
            def finish(self, *args, **kwargs): return {}
        options = dr.normalize({'enabled': True, 'seed': 17, 'background_source': 'simscene', 'layout': True})
        with tempfile.TemporaryDirectory() as temp:
            executor = SimpleNamespace(_workcell_mode='bench', _base_cmd=None)
            runner = HumanCollectionRunner(executor, Path(temp), temp, Recorder)
            record = {'seed': 17, 'background_source': 'simscene', 'objects': [{'source_sha256': 'known'}]}
            with patch.object(dr, 'prepare_episode', return_value=record), \
                    patch('scripts.workcell_plugin.run_verified_human', side_effect=lambda *args: events.append(('motion', None)) or {'pass': True}):
                runner.run('valve_1_positive', genie=options)
            self.assertEqual(events[0], ('record', {'action': events[0][1]['action'],
                             'instruction': '阀门1：正转90°', 'arms':['right_arm'],
                             'control_source':'program', 'control_state':'active',
                             'execution_mode': 'robot_contact', 'scene_mode': 'bench', 'genie': record}))
            self.assertEqual(events[1][0], 'motion')
            runner = HumanCollectionRunner(executor, Path(temp), temp, Recorder)
            with patch.object(dr, 'prepare_episode', side_effect=RuntimeError('背景侵入巡检区')), \
                    patch('scripts.workcell_plugin.run_verified_human') as motion:
                with self.assertRaisesRegex(RuntimeError, '巡检区'):
                    runner.run('valve_1_positive', genie=options)
                motion.assert_not_called()


if __name__ == '__main__':
    unittest.main()
