import json
import tempfile
import unittest
from pathlib import Path

from scripts.inspect_human_geniesim import inspect_episode


class EpisodeInspectionTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.row = {
            'sample_index': 0, 'sim_time': 1.0, 'joint_names': ['joint_a'],
            'joint_position': [0.2], 'joint_velocity': [0.0],
            'position_target': [0.3], 'velocity_target': None, 'images': [],
        }
        self.write({'schema_version': 'human_episode_v1'}, {
            'schema_version': 'human_episode_v1', 'recording_status': 'completed',
            'sample_count': 1, 'image_count': 0,
        }, [self.row])

    def write(self, metadata, result, rows):
        (self.root / 'metadata.json').write_text(json.dumps(metadata), encoding='utf-8')
        (self.root / 'result.json').write_text(json.dumps(result), encoding='utf-8')
        (self.root / 'samples.jsonl').write_text(
            ''.join(json.dumps(row) + '\n' for row in rows), encoding='utf-8')

    def test_complete_state_only_episode_does_not_claim_compatibility(self):
        report = inspect_episode(self.root)
        self.assertEqual(report['errors'], [])
        self.assertFalse(report['official_geniesim_compatible'])
        self.assertEqual(report['missing_target_counts']['velocity_target'], 1)
        self.assertTrue(any('没有记录图像' in x for x in report['warnings']))

    def test_missing_image_and_unfinished_result_fail(self):
        self.row['images'] = [{'camera_path': '/camera', 'path': 'images/missing.png', 'read_sim_time': 1.0}]
        self.write({'schema_version': 'human_episode_v1'}, {
            'schema_version': 'human_episode_v1', 'recording_status': 'failed',
            'sample_count': 1, 'image_count': 1,
        }, [self.row])
        report = inspect_episode(self.root)
        self.assertTrue(any('图像路径无效' in x for x in report['errors']))
        self.assertTrue(any('未标记为完成' in x for x in report['errors']))

    def test_inconsistent_joint_order_and_time_are_detected(self):
        other = dict(self.row, sample_index=1, sim_time=0.5, joint_names=['joint_b'])
        self.write({'schema_version': 'human_episode_v1'}, {
            'schema_version': 'human_episode_v1', 'recording_status': 'completed',
            'sample_count': 2, 'image_count': 0,
        }, [self.row, other])
        report = inspect_episode(self.root)
        self.assertTrue(any('关节名称或顺序' in x for x in report['errors']))
        self.assertTrue(any('非严格递增' in x for x in report['errors']))


if __name__ == '__main__':
    unittest.main()
