"""当前位置检查独立于历史任务，合适时不下发任何底盘目标。"""
import sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from asset_approach import AssetApproach
from swerve_base import STEERING_JOINTS,WHEEL_JOINTS
class Narrow:
    def __init__(self,*args):pass
    def refresh(self,**kwargs):pass
    def check(self,*args,**kwargs):return {'safe':True}
class PositionTests(unittest.TestCase):
    def setUp(self):
        self.mock=patch.dict(sys.modules,{'navigation_narrowphase':SimpleNamespace(NavigationNarrowphase=Narrow)});self.mock.start()
        self.commands=[]
        world=SimpleNamespace(current_time=0.,is_playing=lambda:True,play=lambda:None)
        safety=SimpleNamespace(q=np.zeros(8),poses={},check=lambda **kw:{'safe':True})
        self.e=SimpleNamespace(world=world,_base_cmd=None,_arm_transit_safety=safety,
          articulation=SimpleNamespace(dof_names=list(STEERING_JOINTS+WHEEL_JOINTS),get_joint_positions=lambda:np.zeros((1,8)),
           _physics_view=SimpleNamespace(shared_metatype=SimpleNamespace(fixed_base=False))),
          set_base_velocity=lambda *a,**kw:self.commands.append((a,kw)))
        self.a=AssetApproach(SimpleNamespace(executor=self.e));self.xy=np.zeros(3);self.goal=np.array([.02,0.,0.])
        self.a.pose=lambda:(self.xy.copy(),np.zeros(3));self.a.target=lambda *a:(self.goal.copy(),np.zeros(3))
    def tearDown(self):self.mock.stop()
    def stable(self):
        for t in np.arange(0.,.301,.025):self.e.world.current_time=float(t);self.a.observe_stationary()
    def test_suitable_actual_pose_reuses_without_history_or_wheel_commands(self):
        self.stable();self.a.state={'phase':'cancelled','asset_id':'other','source':'cabinet'}
        self.assertTrue(self.a.at_target('green'))
        result=self.a.request('green');self.assertEqual(result['phase'],'arrived')
        self.assertTrue(result['reused_current_position']);self.assertFalse(self.commands)
    def test_old_arrived_cannot_override_actual_wrong_position_or_facing(self):
        self.stable();self.a.state={'phase':'arrived','asset_id':'green','source':'l3'}
        self.goal[0]=.1;self.assertFalse(self.a.at_target('green'))
        self.goal[0]=.01;self.goal[2]=.1;self.assertFalse(self.a.at_target('green'))
    def test_near_pose_collects_actual_stop_window_without_moving(self):
        r=self.a.request('green');self.assertEqual(r['phase'],'checking_position');self.assertFalse(self.commands)
        for t in np.arange(.025,.351,.025):
            self.e.world.current_time=float(t);self.a.step(.025)
            if self.a.state['phase']=='arrived':break
        self.assertEqual(self.a.state['phase'],'arrived');self.assertFalse(self.commands)
    def test_active_navigation_is_never_reused_even_during_braking(self):
        self.stable();self.a.state['phase']='preparing'
        self.assertFalse(self.a.at_target('green'))

    def test_active_drive_or_obstacle_refuses_reuse(self):
        self.stable();self.e._base_cmd={'vx':.1};self.assertFalse(self.a.at_target('green'))
        self.e._base_cmd=None;self.e._arm_transit_safety.check=lambda **kw:{'safe':False}
        self.assertFalse(self.a.at_target('green'))
if __name__=='__main__':unittest.main()
