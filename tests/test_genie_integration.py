"""随机化复现、模型输出边界和原数采生命周期的回归。"""
import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from scripts import genie_bridge, genie_runtime
from scripts.human_collection_runner import HumanCollectionRunner


class RandomizationTests(unittest.TestCase):
    def test_local_seed_does_not_pollute_other_random_streams_or_accumulate(self):
        profile = json.loads(genie_bridge.CONFIG.read_text())['light_profile']
        baseline = [{'path': '/World/Light', 'intensity': 800., 'temperature': 6500.}]
        original = json.loads(json.dumps(baseline))
        np.random.seed(123)
        expected = np.random.uniform(size=5)
        np.random.seed(123)
        first = genie_runtime.sample_light_values(42, baseline, profile)
        again = genie_runtime.sample_light_values(42, baseline, profile)
        second = genie_runtime.sample_light_values(43, baseline, profile)
        self.assertEqual(first, again)
        self.assertNotEqual(first, second)
        self.assertEqual(original, baseline)
        np.testing.assert_array_equal(expected, np.random.uniform(size=5))
        for seed in range(200):
            value = genie_runtime.sample_light_values(seed, baseline, profile)[0]
            self.assertTrue(.1 <= value['intensity_ratio'] <= 2.)
            self.assertTrue(.4 <= value['temperature_ratio'] <= 1.6)

    def test_asset_file_integrity_and_physics_scope_are_required(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / 'scene.usdc'
            path.write_bytes(b'checked scene')
            plan = {'schema_version': 'genie_scene_plan_v1', 'physics_enabled': False,
                    'objects': [{}], 'bounds': [{'min': [0, 0, 0], 'max': [1, 1, 1]}],
                    'scene_path': str(path), 'scene_sha256': genie_bridge.hashlib.sha256(path.read_bytes()).hexdigest()}
            self.assertEqual(genie_runtime.validate_plan(plan), path)
            path.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError, 'hash'):
                genie_runtime.validate_plan(plan)
            plan['physics_enabled'] = True
            with self.assertRaisesRegex(ValueError, '静态背景'):
                genie_runtime.validate_plan(plan)

    def test_protected_regions_reject_overlap_with_margin(self):
        region = [('robot', np.zeros(3), np.ones(3))]
        self.assertEqual(genie_runtime._overlap(np.array([1.1, 0., 0.]), np.array([2., 1., 1.]), region), 'robot')
        self.assertIsNone(genie_runtime._overlap(np.array([1.3, 0., 0.]), np.array([2., 1., 1.]), region))

    def test_rotated_object_bounds_include_corners_and_keep_height(self):
        box = {'min': [-1., -.2, 0.], 'max': [1., .2, .5]}
        lo, hi = genie_runtime.moved_bounds(box, np.zeros(3), np.array([3., 4., 0.]), np.pi/2)
        np.testing.assert_allclose(lo, [2.8, 3., 0.])
        np.testing.assert_allclose(hi, [3.2, 5., .5])


class ModelTests(unittest.TestCase):
    def request(self, content):
        response = io.BytesIO(json.dumps({'choices': [{'message': {'content': content}}]}).encode())
        return patch.object(genie_bridge.urllib.request, 'urlopen', return_value=response)

    def test_llm_can_only_choose_existing_candidates(self):
        with self.request('{"asset_ids":["known"]}'):
            ids, record = genie_bridge.request_llm_selection('纸箱', [{'asset_id': 'known'}], 1,
                                                             ('http://localhost/v1', 'test', 'secret'))
        self.assertEqual(ids, ['known'])
        self.assertNotIn('secret', json.dumps(record))
        with self.request('{"asset_ids":["invented"]}'):
            with self.assertRaisesRegex(ValueError, '候选列表'):
                genie_bridge.request_llm_selection('纸箱', [{'asset_id': 'known'}], 1,
                                                   ('http://localhost/v1', 'test', 'secret'))

    def test_no_llm_configuration_does_not_pretend_to_generate(self):
        with patch.object(genie_bridge, 'llm_settings', return_value=(None, None, '')):
            with self.assertRaisesRegex(RuntimeError, 'LLM 尚未配置'):
                genie_bridge.request_llm_selection('纸箱', [], 1)


class CollectionTests(unittest.TestCase):
    def test_randomization_is_recorded_before_any_motion_and_failure_prevents_motion(self):
        events = []
        class Recorder:
            def __init__(self, *a, **kw): pass
            def start(self, metadata):
                events.append(('metadata', metadata))
            def finish(self, *a, **kw): return {}
        with tempfile.TemporaryDirectory() as temp:
            executor = SimpleNamespace(_workcell_mode='bench', _base_cmd=None)
            runner = HumanCollectionRunner(executor, Path(temp) / 'episodes', temp, Recorder)
            record = {'seed': 7, 'assets': ['known']}
            with patch.object(genie_runtime, 'prepare_episode', return_value=record), \
                    patch('scripts.workcell_plugin.run_verified_human', side_effect=lambda *a: events.append(('motion', None)) or {'pass': True}):
                runner.run('valve_1_positive', genie={'enabled': True, 'seed': 7})
            self.assertEqual(events[0][1]['genie'], record)
            self.assertEqual(events[1][0], 'motion')
            runner = HumanCollectionRunner(executor, Path(temp) / 'episodes', temp, Recorder)
            with patch.object(genie_runtime, 'prepare_episode', side_effect=RuntimeError('隔离区受阻')), \
                    patch('scripts.workcell_plugin.run_verified_human') as motion:
                with self.assertRaisesRegex(RuntimeError, '隔离区受阻'):
                    runner.run('valve_1_positive', genie={'enabled': True, 'seed': 8})
                motion.assert_not_called()


if __name__ == '__main__':
    unittest.main()
