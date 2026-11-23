"""取消夹持时不得恢复强位置伺服或自动回撤，应等待显式退出。"""
import sys,unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from workcell_cabinet import _hold_cancelled_knob
class Cleanup(unittest.TestCase):
    def test_cancel_preserves_drive_and_grasp_for_explicit_recovery(self):
        calls=[];attributes={'stiffness':SimpleNamespace(Set=lambda x:calls.append(x))}
        contact=SimpleNamespace(_robot_cancel=True,_motion_failed=False,_hold_arm=lambda:calls.append('hold'))
        result={'pass':True};original={'stiffness':500.}
        self.assertTrue(_hold_cancelled_knob(contact,attributes,original,.4,[0.]*6,result))
        self.assertEqual(calls,['hold']);self.assertFalse(result['pass']);self.assertTrue(result['recovery_required'])
        self.assertEqual(contact.pending_recovery['original'],original)
    def test_feedback_failure_also_holds_without_relabeling_user_stop(self):
        contact=SimpleNamespace(_robot_cancel=False,_motion_failed=True,_hold_arm=lambda:None);result={}
        self.assertTrue(_hold_cancelled_knob(contact,{}, {},.4,[0.]*6,result))
        self.assertFalse(result['cancelled'])
    def test_normal_completion_uses_existing_cleanup(self):
        calls=[];contact=SimpleNamespace(_robot_cancel=False,_motion_failed=False,_hold_arm=lambda:calls.append('hold'))
        self.assertFalse(_hold_cancelled_knob(contact,{}, {},.4,[0.]*6,{}));self.assertFalse(calls)
        self.assertFalse(hasattr(contact,'pending_recovery'))
    def test_invalid_tensor_view_is_not_read_again_during_cleanup(self):
        calls=[];contact=SimpleNamespace(_robot_cancel=False,_motion_failed=True,
            executor=SimpleNamespace(_physics_view_fault='Tensor视图失效'),_hold_arm=lambda:calls.append('hold'))
        result={}
        self.assertTrue(_hold_cancelled_knob(contact,{}, {},.4,[0.]*6,result))
        self.assertEqual(calls,[]);self.assertFalse(result['hold']['attempted'])
        self.assertIn('Tensor视图失效',result['hold']['error'])
if __name__=='__main__':unittest.main()
