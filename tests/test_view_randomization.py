"""视野外/遮挡过滤、平面投影与种子独立复现。"""
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np

from scripts.view_randomization import ray_box_distances, visible_samples, sample_material, render_occluder
from scripts.collection_randomization import normalize, prepare_episode, current_metadata


def camera():
    n, f = .1, 100.
    return {'projection': 'perspective', 'world_matrix': np.eye(4).tolist(),
            'projection_matrix': [[1., 0., 0., 0.], [0., 1., 0., 0.],
                                  [0., 0., -(f+n)/(f-n), -1.], [0., 0., -2*f*n/(f-n), 0.]],
            'clipping': [n, f]}


class VisibilityTests(unittest.TestCase):
    def test_hidden_collision_and_trigger_volumes_are_not_optical_occluders(self):
        self.assertFalse(render_occluder('invisible', ['PhysicsCollisionAPI']))
        self.assertFalse(render_occluder('inherited', ['PhysxTriggerAPI']))
        self.assertTrue(render_occluder('inherited', ['PhysicsCollisionAPI']))

    def test_orthographic_clipping_uses_optical_depth(self):
        c = camera()
        n, f = c['clipping']
        c['projection'] = 'orthographic'
        c['projection_matrix'] = [[1., 0., 0., 0.], [0., 1., 0., 0.],
                                  [0., 0., -2/(f-n), 0.], [0., 0., -(f+n)/(f-n), 1.]]
        self.assertGreater(visible_samples(c, [-1, -1, -5], [1, 1, -4]), 0)
        self.assertEqual(visible_samples(c, [-1, -1, -100.06], [1, 1, -100.05]), 0)
    def test_off_camera_and_behind_camera_surfaces_are_skipped(self):
        c = camera()
        self.assertGreater(visible_samples(c, [-1, -1, -5], [1, 1, -4]), 0)
        self.assertEqual(visible_samples(c, [-1, -1, 4], [1, 1, 5]), 0)
        self.assertEqual(visible_samples(c, [10, 10, -3], [11, 11, -2]), 0)
        self.assertEqual(visible_samples(c, [-1, -1, -150], [1, 1, -140]), 0)

    def test_background_behind_foreground_occluder_is_not_randomized(self):
        self.assertEqual(visible_samples(camera(), [-1, -1, -5], [1, 1, -4],
                                        [([-1, -1, -2], [1, 1, -1])]), 0)

    def test_zero_thickness_floor_and_parallel_rays(self):
        distances = ray_box_distances(np.array([[0., 0., 1.], [0., 0., 1.], [2., 0., 1.]]),
                                     np.array([[0., 0., -1.], [1., 0., 0.], [0., 0., -1.]]),
                                     [-1., -1., 0.], [1., 1., 0.])
        self.assertEqual(distances[0], 1.)
        self.assertTrue(np.isinf(distances[1:]).all())

    def test_seed_reproduces_materials_without_global_rng_or_path_order_coupling(self):
        np.random.seed(11)
        expected = np.random.random(3)
        np.random.seed(11)
        first = sample_material(21, '/World/ground_plane/geom')
        sample_material(21, '/World/Wall')
        self.assertEqual(first, sample_material(21, '/World/ground_plane/geom'))
        self.assertNotEqual(first, sample_material(22, '/World/ground_plane/geom'))
        np.testing.assert_array_equal(np.random.random(3), expected)


class PipelineTests(unittest.TestCase):
    def test_background_only_needs_no_generated_objects_and_routes_to_view_preparation(self):
        options = normalize({'enabled': True, 'seed': 1, 'background': True, 'lights': False,
                             'layout': False, 'visible_only': True, 'camera_path': '/Camera'})
        executor = SimpleNamespace(world=SimpleNamespace(is_playing=lambda: False))
        with patch('scripts.view_randomization.apply', return_value={'seed': 1, 'objects_generated': 0}) as apply:
            record = prepare_episode(executor, options)
        apply.assert_called_once()
        self.assertTrue(record['randomized_this_episode'])
        self.assertEqual(record['objects_generated'], 0)

    def test_disabled_capture_keeps_explicit_preview_context_without_new_sampling(self):
        executor = SimpleNamespace(_collection_view_randomization={'last_record': {'seed': 9, 'camera': {'path': '/Camera'}}})
        with patch('scripts.collection_randomization.visual_context', return_value={'known': True}):
            record = current_metadata(executor)
        self.assertEqual(record['seed'], 9)
        self.assertFalse(record['randomized_this_episode'])
        self.assertNotIn('randomized_this_episode', executor._collection_view_randomization['last_record'])


if __name__ == '__main__':
    unittest.main()
