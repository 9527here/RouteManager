"""稳定指尖参考、真实物理步进和下把手接触的回归。"""
import sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from l3_manipulation import L3Manipulation,bounded_turn_after_grip
from l3_contact_grasp import require_lower_handle_contacts
class Contract(unittest.TestCase):
    def test_rigid_pad_reference_is_continuous_under_tiny_rotation(self):
        c=L3Manipulation.__new__(L3Manipulation)
        box=np.array([[x,y,z]for x in [-.001,.001]for y in [-.0115,.0115]for z in [-.02,.02]])
        table={'right_gripper_base_link':(np.zeros(3),[1.,0,0,0]),'left':(np.array([-.005,0,.26]),[1.,0,0,0]),'right':(np.array([.005,0,.26]),[1.,0,0,0])}
        c.executor=SimpleNamespace(_link_pose_table=lambda:table)
        c.pad_sources=[{'body':n,'support_vertices_local_m':box.tolist()}for n in ['left','right']]
        first=c.pad_measure()[0];self.assertAlmostEqual(c.pad_measure()[3],8.)
        refs=c._front_reference_points
        table['left']=(table['left'][0],Rotation.from_rotvec([0.,1e-6,0.]).as_quat(scalar_first=True))
        second=c.pad_measure()[0];self.assertLess(np.linalg.norm(second-first),1e-6);self.assertIs(c._front_reference_points,refs)
    def test_paused_physics_is_rejected_without_waiting_for_tracking_timeout(self):
        c=L3Manipulation.__new__(L3Manipulation)
        with tempfile.TemporaryDirectory()as d:
            c.output=Path(d);c.station=SimpleNamespace(_robot_cancel=False)
            c.executor=SimpleNamespace(world=SimpleNamespace(current_time=0.),step=lambda **kw:None)
            with self.assertRaisesRegex(RuntimeError,'没有推进'):c._contact_step()
    def test_regrasp_recomputes_remaining_angle_without_driving_past_zero(self):
        goal,delta=bounded_turn_after_grip(14.,0.,0.,900.,270.)
        self.assertEqual(goal,0.);self.assertEqual(delta,-14.)
        goal,delta=bounded_turn_after_grip(760.,774.,0.,900.,270.)
        self.assertEqual(goal,774.);self.assertEqual(delta,14.)
        with self.assertRaises(ValueError):bounded_turn_after_grip(0.,-6.,0.,900.,270.)

    def test_station_initializes_busy_flags_before_ui_polling(self):
        from l3_station import L3Station
        station=L3Station(SimpleNamespace(),SimpleNamespace(),Path('/tmp'))
        self.assertFalse(station._robot_busy);self.assertIsNone(station._pending_action)

    def test_reported_dial_contact_is_not_lower_handle_success(self):
        with self.assertRaisesRegex(RuntimeError,'圆盘'):
            require_lower_handle_contacts({'events':[{'normal_impulse_magnitude_Ns':.01,'colliders':['/robot/pad','/knob/GripCollisionDial']}]})
        require_lower_handle_contacts({'events':[{'normal_impulse_magnitude_Ns':.01,'colliders':['/robot/pad','/knob/GripCollisionHandle']}]})
        with self.assertRaisesRegex(RuntimeError,'底座'):
            require_lower_handle_contacts({'events':[{'normal_impulse_magnitude_Ns':.01,'colliders':['/robot/pad','/knob/GripCollisionBaseDisk']}]})
        require_lower_handle_contacts({'events':[{'normal_impulse_magnitude_Ns':.01,'colliders':['/robot/pad','/knob/GripCollisionCenterHandle']}]})
if __name__=='__main__':unittest.main()
