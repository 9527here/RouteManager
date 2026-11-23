"""暂停时请求应启动回调；初始化拒绝或固定底盘不能启动。"""
import sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from asset_approach import AssetApproach
from l3_action_plugin import ChineseActionsMixin
class World:
    def __init__(self):self.play_count=0
    def is_playing(self):return bool(self.play_count)
    def play(self):self.play_count+=1
class Startup(unittest.TestCase):
    def make(self,folder,safe=True,fixed=False):
        world=World();commands=[]
        e=SimpleNamespace(world=world,_base_cmd=None,_base_cfg={},
          articulation=SimpleNamespace(_physics_view=SimpleNamespace(shared_metatype=SimpleNamespace(fixed_base=fixed))),
          _arm_transit_safety=SimpleNamespace(check=lambda **kw:{'safe':safe,'violations':['近障碍'] if not safe else []}),
          set_render_interval=lambda n:None,get_base_drive_info=lambda:{'steering_reference':{}},
          set_base_velocity=lambda *a,**kw:commands.append((a,kw)))
        a=AssetApproach(SimpleNamespace(executor=e));a.output=Path(folder)
        a.pose=lambda:(np.zeros(3),np.zeros(3))
        a.target=lambda *args:(np.array([2.,0.,0.]),np.zeros(3))
        return a,world,commands
    def test_paused_valid_request_resumes(self):
        with tempfile.TemporaryDirectory()as d:
            a,w,c=self.make(d);r=a.request('object_0')
            self.assertEqual(r['phase'],'preparing');self.assertEqual(w.play_count,1)
    def test_safety_refusal_does_not_play(self):
        with tempfile.TemporaryDirectory()as d:
            a,w,c=self.make(d,safe=False);r=a.request('object_0')
            self.assertEqual(r['phase'],'failed');self.assertEqual(w.play_count,0)
            self.assertTrue(r['error_type']);self.assertIn('近障碍',r['message'])
    def test_fixed_base_refusal_writes_no_wheel_command(self):
        with tempfile.TemporaryDirectory()as d:
            a,w,c=self.make(d,fixed=True);r=a.request('object_0')
            self.assertEqual(r['phase'],'failed');self.assertFalse(c);self.assertEqual(w.play_count,0)
    def test_paused_already_arrived_action_resumes_without_replanning(self):
        w=World()
        s=SimpleNamespace(executor=SimpleNamespace(world=w),_approach_busy=lambda:False,
          _get_approach=lambda:SimpleNamespace(at_target=lambda *a,**k:True))
        self.assertFalse(ChineseActionsMixin._navigate_before(s,'l3','object_0','command',{}))
        self.assertEqual(w.play_count,1)
if __name__=='__main__':unittest.main()
