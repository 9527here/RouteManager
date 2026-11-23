"""批采优化不得串环境、使用陈旧目标或用重复画面冒充随机化。"""
from _bootstrap import ROOT
import sys
import types
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
import numpy as np
from humanoid_valve_lab_scope import EnvironmentScope,BatchIsolation
from humanoid_valve_lab_visuals import configurations
from humanoid_valve_lab_recorder import HumanoidValveRecorder
from valve_feedback_cache import FeedbackReader
from l3_live_preview import split_tiles


class Isolation(unittest.TestCase):
    def test_namespace_boundary_does_not_include_other_environment(self):
        owner=SimpleNamespace(check=Mock());scope=EnvironmentScope(owner,1)
        self.assertTrue(scope.contains('/World/envs/env_1/Workcell/Robot/HiddenCube'))
        self.assertTrue(scope.contains('/World/ground_plane/GroundPlane/CollisionPlane'))
        self.assertFalse(scope.contains('/World/envs/env_10/Workcell/Robot'))
        self.assertFalse(scope.contains('/World/envs/env_0/Workcell/Robot'))

    def test_fresh_body_bounds_and_notice_are_checked_before_cache_reuse(self):
        item=BatchIsolation.__new__(BatchIsolation);tick=[0];pose=np.array([[0.,0.,0.,0.,0.,0.,1.]])
        item.sim=SimpleNamespace(get_physics_step_count=lambda:tick[0])
        item.interface=SimpleNamespace(view=SimpleNamespace(get_transforms=lambda:pose))
        item.guard=Mock();item.last_tick=None;item.minimum_clearance=float('inf')
        item.half_width=8.;item.centers=np.zeros((1,2));item.radii=np.array([1.])
        item.check();self.assertEqual(item.minimum_clearance,7.)
        item.guard.check.side_effect=RuntimeError('新增隐藏碰撞体')
        with self.assertRaisesRegex(RuntimeError,'隐藏'):item.check()
        item.guard.check.side_effect=None;tick[0]=1;pose[0,0]=7.1
        with self.assertRaisesRegex(RuntimeError,'边界'):item.check()


class VisualSeeds(unittest.TestCase):
    def test_repeatable_independent_and_comparable_between_one_and_four(self):
        four=configurations(20261110,4)
        self.assertEqual(four,configurations(20261110,4))
        self.assertEqual(four[0],configurations(20261110,1)[0])
        self.assertEqual(len({x['seed'] for x in four}),4)
        self.assertEqual(len({x['scene']['id'] for x in four}),4)
        self.assertEqual(len({x['floor']['floor_style'] for x in four}),4)
        self.assertNotEqual(four,configurations(20261111,4))
        for row in four:
            self.assertFalse(row['physics_randomized'])
            for light in row['lights']:
                self.assertGreater(light['position_m'][2],5.)
                self.assertLess(light['direction_local'][2],-.95)
                self.assertAlmostEqual(np.linalg.norm(light['direction_local']),1.)
                self.assertGreaterEqual(light['temperature'],5000.)
                self.assertLessEqual(light['temperature'],6200.)


class FeedbackAndRender(unittest.TestCase):
    def test_tiled_camera_buffer_order_preserves_environment_identity(self):
        frame=np.zeros((720,960,4),np.uint8)
        for i in range(4):frame[(i//2)*360:(i//2+1)*360,(i%2)*480:(i%2+1)*480,:3]=i+1
        images=split_tiles(frame,4)
        self.assertEqual(images.shape,(4,360,480,3))
        for i in range(4):self.assertTrue(np.all(images[i]==i+1))
        self.assertIsNone(split_tiles(frame[:360],4))
        pair=split_tiles(frame[:360],2)
        self.assertEqual(pair.shape,(2,360,480,3))
        np.testing.assert_array_equal(pair,images[:2])
    def test_same_tick_reuses_physics_but_reads_current_target_and_guard(self):
        stage=object();omni=types.ModuleType('omni');usd=types.ModuleType('omni.usd')
        usd.get_context=lambda:SimpleNamespace(get_stage=lambda:stage);omni.usd=usd
        reader=FeedbackReader.__new__(FeedbackReader);reader.stage=stage;reader.guard=Mock()
        target=np.array([[.8,.2]])
        view=SimpleNamespace(get_dof_position_targets=lambda:target)
        executor=SimpleNamespace(_require_robot=Mock(),_feedback_cache_by_tick=True,
            articulation=SimpleNamespace(_physics_view=view),world=SimpleNamespace(current_time=1.,is_playing=lambda:True,pause=Mock()))
        reader.executor=executor;reader.frame_time=1.
        reader.last_result={'state':{'cmd_positions':[0.,0.],'positions':[.1,.3]}}
        with patch.dict(sys.modules,{'omni':omni,'omni.usd':usd}):
            result=reader()
            self.assertEqual(result['state']['cmd_positions'],[.8,.2])
            self.assertEqual(reader.last_result['state']['cmd_positions'],[0.,0.])
            reader.guard.check.side_effect=RuntimeError('geometry changed')
            with self.assertRaisesRegex(RuntimeError,'geometry'):reader()
        executor.world.pause.assert_called_once()

    def test_preview_between_rgb_samples_does_not_trigger_extra_render(self):
        reader=HumanoidValveRecorder.__new__(HumanoidValveRecorder)
        reader.camera=Mock();reader.args=SimpleNamespace(rgb=True,preview=True)
        reader.sim=SimpleNamespace(get_physics_step_count=lambda:1,render=Mock())
        reader.pending=[];reader.next_preview=0.
        reader.update_images()
        reader.sim.render.assert_not_called();reader.camera.read_rgb.assert_not_called()


if __name__=='__main__':unittest.main()
