"""统一目录只接已验证执行器；模式切换与真实失败不能伪报完成。"""
import sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
import verified_human_actions as catalog
import workcell_plugin as plugin
class VerifiedActions(unittest.TestCase):
    def test_catalog_contains_existing_actions_without_fixture_promotion(self):
        rows=catalog.actions();ids=[r['id']for r in rows]
        self.assertEqual(len(rows),9);self.assertEqual(len(ids),len(set(ids)))
        self.assertTrue({'l3_green','cabinet_button','cabinet_knob'}<=set(ids))
        self.assertFalse(any('plate' in n or 'selector' in n for n in ids))
        with self.assertRaises(ValueError):catalog.resolve('plate_out')
    def test_valve_dispatch_retains_mode_and_feedback_check(self):
        with tempfile.TemporaryDirectory()as d:
            e=SimpleNamespace(_workcell_mode='mobile');calls=[]
            def load(executor,output,mode):executor._workcell_mode=mode;calls.append(mode)
            with patch.object(plugin,'load',side_effect=load),patch.object(plugin,'action',return_value={'success':True})as action:
                result=plugin.run_verified_human(e,d,'valve_3_negative')
            self.assertTrue(result['success']);self.assertEqual(calls,['bench'])
            self.assertEqual(action.call_args.args[-3:],('valve',2,-90.))
            self.assertEqual(e._workcell_human_state['status'],'completed')
    def test_stop_during_scene_switch_never_restarts_action(self):
        with tempfile.TemporaryDirectory()as d:
            e=SimpleNamespace(_workcell_mode='mobile')
            def stop_on_load(*args):e._workcell_stop_epoch=1
            with patch.object(plugin,'load',side_effect=stop_on_load),patch.object(plugin,'action')as execute:
                with self.assertRaises(InterruptedError):plugin.run_verified_human(e,d,'valve_1_positive')
            execute.assert_not_called()
            self.assertEqual(e._workcell_human_state['status'],'failed')

    def test_actual_failed_feedback_is_not_completed(self):
        with tempfile.TemporaryDirectory()as d:
            e=SimpleNamespace(_workcell_mode='bench')
            with patch.object(plugin,'action',return_value={'success':False}):
                with self.assertRaises(RuntimeError):plugin.run_verified_human(e,d,'valve_1_positive')
            self.assertEqual(e._workcell_human_state['status'],'failed')
            self.assertFalse(e._workcell_human_executing)
    def test_busy_l3_is_not_submitted_again(self):
        with tempfile.TemporaryDirectory()as d:
            e=SimpleNamespace(_workcell_mode='mobile',_l3_station=SimpleNamespace(_robot_busy=True))
            with self.assertRaisesRegex(RuntimeError,'尚未完成'):plugin.run_verified_human(e,d,'l3_green')
if __name__=='__main__':unittest.main()
