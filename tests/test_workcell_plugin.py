"""控制模式拒绝须发生在任何Isaac操作之前。"""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
import tempfile
spec=importlib.util.spec_from_file_location('workcell_plugin',Path(__file__).parents[1]/'scripts/workcell_plugin.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class ControlModes(unittest.TestCase):
    def test_bench_rejects_movement(self):
        with tempfile.TemporaryDirectory() as out:
            with self.assertRaisesRegex(RuntimeError,'台架底盘固定'):
                m.action(SimpleNamespace(_workcell_mode='bench'),out,'move_front')
    def test_mobile_rejects_unverified_valve_parking(self):
        with tempfile.TemporaryDirectory() as out:
            with self.assertRaisesRegex(RuntimeError,'驻车'):
                m.action(SimpleNamespace(_workcell_mode='mobile'),out,'valve')
    def test_double_motion_rejected(self):
        with tempfile.TemporaryDirectory() as out:
            with self.assertRaisesRegex(RuntimeError,'正在行走'):
                m.action(SimpleNamespace(_workcell_mode='mobile',_workcell_motion={'active':True}),out,'move_left')
if __name__=='__main__':unittest.main()

class MotionSafety(unittest.TestCase):
    def test_nonfinite_pose_pauses_and_latches(self):
        import numpy as np
        paused=[]
        e=SimpleNamespace(_workcell_motion={'start':np.zeros(3),'time':0.,'vx':.1,'vy':0.},
          _base_cmd={'vx':.1},world=SimpleNamespace(current_time=0.,pause=lambda:paused.append(True)),
          _swerve_base_pose=lambda:np.array([np.nan,0.,0.]),_swerve_base_ypr=lambda:np.zeros(3))
        m.motion_step(e,.01)
        self.assertTrue(paused)
        self.assertIsNone(e._workcell_motion)
        self.assertIn('非有限',e._physics_view_fault)
