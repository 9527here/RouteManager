"""封存可见性、跨目录导出、完整性及历史读端回归。"""

import concurrent.futures
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import h5py
import numpy as np

from scripts.export_human_hdf5 import export_episode
from scripts.human_episode_recorder import HumanEpisodeRecorder
from scripts.human_episode_replay import LEGACY, LEGACY_H5, replay_frames, validate
from scripts.human_episode_store import MANIFEST, fingerprint, manifest, read_json, recover
from scripts.inspect_human_geniesim import inspect_episode


class ExportTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.data = self.root / '原始数据'

    def save(self, ep='动作', rgb=False):
        clock = [1000]
        art = SimpleNamespace(
            dof_names=['right_arm_1_joint', 'right_gripper_right_2_joint'],
            get_dof_types=lambda: ['rotation'] * 2,
            get_joint_positions=lambda: [[1.0, 0.3]],
            get_joint_velocities=lambda: [[0.0, 0.0]],
        )
        executor = SimpleNamespace(
            articulation=art,
            world=SimpleNamespace(current_time=0.5),
            _cameras={'/camera': SimpleNamespace(get_rgba=lambda: np.full((6, 8, 4), 127, np.uint8))},
        )
        rec = HumanEpisodeRecorder(
            executor, self.data / ep, '阀门', camera_paths=['/camera'] if rgb else (), clock=lambda: clock[0]
        )
        rec.start({'instruction': '转动阀门', 'control_source': 'program', 'control_state': 'active'})
        rec.sample(rendered=rgb)
        rec.dispatched([0, 1], [1.5, 0.35])
        clock[0] += 100_000_000
        report = rec.finish('completed', {'pass': True})
        self.assertEqual(report['recording_status'], 'completed', report)
        self.assertFalse(report['training_ready'])  # 夹爪主动关节弧度不能冒充米制开口。
        return rec.episode_path

    def test_portable_copy_preserves_files_and_uses_no_codecs(self):
        src = self.save(rgb=True)
        self.assertEqual(len(list(replay_frames(src))), 3)
        with patch('subprocess.Popen', side_effect=AssertionError('禁止重新编解码')):
            dest = Path(export_episode(src, self.root / '移动后')['output'])
            with self.assertRaises(FileExistsError):
                export_episode(src, self.root / '移动后')
        self.assertEqual(src.read_bytes(), dest.read_bytes())
        self.assertEqual(manifest(self.data), manifest(dest.parent.parent))
        self.data.rename(self.root / '原数据已移动')
        self.assertEqual(len(list(replay_frames(dest))), 3)
        with h5py.File(dest) as h:
            self.assertEqual(
                json.loads(h['aligned'].attrs['definition_json'])['names'],
                ['right_joint1', 'right_gripper_width'],
            )
            self.assertFalse(h['aligned/valid/action'][:, 1].any())
            self.assertFalse(h['aligned/valid/observation.state'][:, 1].any())
            self.assertNotIn('segments_json', h['aligned'])

    def test_uncommitted_hash_corruption_and_escape_block_export(self):
        path = self.save(rgb=True)
        dest = self.root / 'out'
        with h5py.File(path) as h:
            uri = next(iter(read_json(h['aligned'], 'videos_json').values()))['asset']['uri']
        video = self.data / uri
        original = video.read_bytes()
        video.write_bytes(b'corrupt')
        with self.assertRaisesRegex(ValueError, '动作'):
            export_episode(path, dest)
        self.assertFalse(dest.exists())
        video.write_bytes(original)
        index = self.data / MANIFEST
        line = index.read_text()
        r = json.loads(line)
        r['video_assets'][0]['uri'] = '../outside.mp4'
        index.write_text(json.dumps(r) + '\n')
        with self.assertRaisesRegex(ValueError, '相对路径'):
            export_episode(path, dest)
        index.write_text('')
        with self.assertRaisesRegex(ValueError, '动作'):
            list(replay_frames(path))
        index.write_text(line)
        path.write_bytes(path.read_bytes() + b'x')
        with self.assertRaisesRegex(ValueError, 'SHA-256'):
            export_episode(path, dest)

    def test_failure_between_renames_and_manifest_keeps_orphan_invisible(self):
        src = self.save(rgb=True)
        dest = self.root / '目标'
        from scripts import human_episode_store as store

        atomic = store.atomic_text

        def fail_index(path, text):
            if path.name == 'episodes.jsonl' and text:
                raise OSError('manifest write failed')
            atomic(path, text)

        with patch.object(store, 'atomic_text', side_effect=fail_index):
            with self.assertRaisesRegex(OSError, 'manifest write'):
                export_episode(src, dest)
        orphan = dest / 'episodes' / src.name
        self.assertTrue(orphan.exists())
        self.assertEqual(manifest(dest), {})
        with self.assertRaisesRegex(ValueError, '动作'):
            next(replay_frames(orphan))
        isolated = recover(dest, src.stem)
        self.assertTrue((isolated / 'episodes' / src.name).is_file())
        self.assertEqual(validate(export_episode(src, dest)['output'])['quality_status'], 'PASS')

    def test_readback_rejects_invented_aligned_action_after_rehash(self):
        path = self.save()
        with h5py.File(path, 'r+') as h:
            h['aligned/valid/action'][0, 1] = True
            h['aligned/action'][0, 1] = 0.03
        row = json.loads((self.data / MANIFEST).read_text())
        row.update(fingerprint(path))
        (self.data / MANIFEST).write_text(json.dumps(row) + '\n')
        with self.assertRaisesRegex(ValueError, '/action/right_gripper_width'):
            validate(path)

    def test_parallel_commits_and_manifest_version(self):
        with concurrent.futures.ThreadPoolExecutor(2) as pool:
            paths = list(pool.map(self.save, ['first', 'second']))
        self.assertEqual(len(manifest(self.data)), 2)
        self.assertEqual([validate(p)['episode_id'] for p in paths], ['first', 'second'])
        index = self.data / 'dataset.json'
        meta = json.loads(index.read_text())
        self.assertEqual(meta['manifest_version'], '2')
        meta['manifest_version'] = 2
        index.write_text(json.dumps(meta))
        with self.assertRaisesRegex(ValueError, 'manifest_version'):
            list(replay_frames(paths[0]))

    def test_legacy_lab_reads_one_environment_in_its_original_timebase(self):
        batch = self.root / 'lab'
        batch.mkdir()
        (batch / 'manifest.json').write_text(json.dumps({'schema': 'humanoid_valve_contact_v1'}))
        with h5py.File(batch / 'episodes.h5', 'w') as h:
            h.attrs['schema'] = 'humanoid_valve_contact_v1'
            for i in range(2):
                group = h.create_group(f'episodes/{i:06d}')
                group.attrs['metadata_json'] = json.dumps({'joint_names': ['a']})
                for k, v in dict(
                    time=[0.1],
                    next_time=[0.2],
                    next_q=[[i]],
                    next_qd=[[0.1]],
                    action_position_target=[[0.5]],
                    phase=[b'turn'],
                    rgb_state_index=[0],
                ).items():
                    group.create_dataset(k, data=v)
        with self.assertRaisesRegex(ValueError, 'episode-id'):
            next(replay_frames(batch))
        (row,) = replay_frames(batch, '1')
        self.assertEqual(row['joint_position'], [1])
        self.assertFalse(row['training_valid'])
        self.assertEqual(row['rgb_source_row'], 0)
        self.assertNotIn('timestamp_ns', row)

    def test_historical_directory_and_hdf5_keep_original_clock_and_unknowns(self):
        legacy = self.root / 'old'
        legacy.mkdir()
        rows = [
            dict(
                sample_index=0,
                sim_time=4.5,
                joint_names=['a'],
                joint_position=[0.1],
                joint_velocity=[0.0],
                position_target=None,
                images=[],
            )
        ]
        metadata = dict(schema_version=LEGACY, action_id='green')
        result = dict(
            schema_version=LEGACY,
            recording_status='completed',
            sample_count=1,
            image_count=0,
            action_success=None,
        )
        (legacy / 'metadata.json').write_text(json.dumps(metadata))
        (legacy / 'result.json').write_text(json.dumps(result))
        text = json.dumps(rows[0]) + '\n'
        (legacy / 'samples.jsonl').write_text(text)
        archive = self.root / 'history.h5'
        with h5py.File(archive, 'w') as h:
            h.attrs['schema_version'] = LEGACY_H5
            for k, v in [
                ('samples_jsonl', text),
                ('metadata_json', json.dumps(metadata)),
                ('result_json', json.dumps(result)),
            ]:
                h.create_dataset(k, data=v, dtype=h5py.string_dtype('utf-8'))
        for path in (legacy, archive):
            (frame,) = replay_frames(path)
            self.assertFalse(frame['training_valid'])
            self.assertEqual(frame['sim_time'], 4.5)
            self.assertNotIn('timestamp_ns', frame)
            self.assertIsNone(frame['position_target'])
            self.assertFalse(inspect_episode(path)['errors'])
            with self.assertRaisesRegex(ValueError, '旧轨迹'):
                export_episode(path, self.root / 'out')
        with h5py.File(archive, 'r+') as h:
            h.attrs['schema_version'] = 'human_episode_hdf5_v9'
        with self.assertRaisesRegex(ValueError, 'v9'):
            list(replay_frames(archive))
