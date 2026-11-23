"""灯状态由有效按压沿切换，释放消抖后才允许再次触发。"""
import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from l3_controls_runtime import L3Controls
class ToggleTests(unittest.TestCase):
    def setUp(self):
        self.r=L3Controls(None,{}, {}, {'button':{'switch_travel_m':.003}}, '')
    def sample(self,stroke,dt=1/240):
        state=self.r._button_feedback('green',stroke,dt);self.r.states['green']=state;return state
    def release(self):
        for _ in range(15):state=self.sample(0.)
        return state
    def test_off_on_release_retains_then_next_press_turns_off(self):
        self.sample(0.);self.assertTrue(self.sample(.0032)['indicator_on'])
        self.assertTrue(self.release()['indicator_on'])
        self.assertFalse(self.sample(.0032)['indicator_on'])
        self.assertFalse(self.release()['indicator_on'])
        self.assertEqual(self.r.states['green']['indicator_transitions'],2)
    def test_holding_and_zero_time_queries_cannot_repeat_toggle(self):
        for _ in range(100):state=self.sample(.0032,0.)
        self.assertTrue(state['indicator_on']);self.assertEqual(state['indicator_transitions'],1)
    def test_contact_bounce_does_not_retrigger_before_full_release(self):
        self.sample(.0032)
        for _ in range(20):self.sample(0.);state=self.sample(.0032)
        self.assertEqual(state['indicator_transitions'],1)
        self.release();self.assertEqual(self.sample(.0032)['indicator_transitions'],2)
    def test_subthreshold_touch_does_not_change_light(self):
        for _ in range(30):state=self.sample(.002)
        self.assertFalse(state['indicator_on']);self.assertEqual(state['indicator_transitions'],0)
if __name__=='__main__':unittest.main()
