"""多环境迁移必须限制本机命名空间、逐环境写目标，并保持共享物理时钟。"""
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import valve_runtime
from humanoid_valve_lab_adapter import NativeArticulation,LabClock
from humanoid_valve_lab_recorder import HumanoidValveRecorder


class Namespaces(unittest.TestCase):
    def test_contact_and_backing_bodies_are_selected_only_from_current_robot(self):
        poses={}
        for root in ['/World/envs/env_0/Robot','/World/envs/env_1/Robot']:
            for leaf in ['right_gripper_left_pad_link','right_gripper_right_pad_link',
                         'right_gripper_left_in_link','right_gripper_right_in_link']:
                poses[root+'/'+leaf]=np.eye(4)
        safety=SimpleNamespace(model=SimpleNamespace(data={'robot_root':'/World/envs/env_1/Robot'},poses0=poses))
        pairs=valve_runtime._contact_pairs(safety,'/World/envs/env_1/Valve/wheel')
        self.assertEqual(len(pairs),2)
        self.assertTrue(all(a.startswith('/World/envs/env_1/Robot/') for a,b in pairs))
        overrides=valve_runtime._tool_backing_clearances(safety,'/wheel',valve_runtime.REFERENCE_POLICY)
        self.assertTrue(all(r['bodies'][0].startswith('/World/envs/env_1/Robot/') for r in overrides))

    def test_one_environment_command_preserves_unselected_targets(self):
        view=SimpleNamespace(check=lambda:True,count=1,max_shapes=96,
            shared_metatype=SimpleNamespace(dof_names=['left','right','base'],link_names=['root']))
        targets=np.array([[.4,.5,.6]],np.float32)
        view.get_dof_position_targets=lambda:targets.copy()
        saved=[]
        view.set_dof_position_targets=lambda values,indices:saved.append((values.copy(),indices.copy()))
        articulation=NativeArticulation(view)
        articulation.set_joint_position_targets([[.8]],joint_indices=[1])
        np.testing.assert_allclose(saved[0][0],[[.4,.8,.6]])
        np.testing.assert_array_equal(saved[0][1],[0])
        view.count=4
        with self.assertRaises(RuntimeError):NativeArticulation(view)

    def test_clock_reads_shared_simulation_and_pause_does_not_step_or_stop_other_environments(self):
        count=[72]
        sim=SimpleNamespace(get_physics_step_count=lambda:count[0],get_physics_dt=lambda:1/240,is_playing=lambda:True)
        first,second=LabClock(sim),LabClock(sim)
        self.assertEqual(first.current_time,second.current_time)
        count[0]+=1
        self.assertAlmostEqual(first.current_time,73/240)
        first.pause()
        self.assertFalse(first.is_playing());self.assertTrue(second.is_playing())


class HumanUiRouting(unittest.TestCase):
    def test_human_batch_never_dispatches_fixture_collector(self):
        from scripts.humanoid_valve_lab_ui import HumanoidValveBatchUI
        with tempfile.TemporaryDirectory() as directory:
            panel=HumanoidValveBatchUI(SimpleNamespace(_l3_station=None))
            panel._collect_output_model=SimpleNamespace(get_value_as_string=lambda:directory)
            panel._collect_rgb_model=SimpleNamespace(get_value_as_bool=lambda:True)
            panel._collect_preview_model=SimpleNamespace(get_value_as_bool=lambda:True)
            panel._show_collection_progress=Mock();panel._show_collection_preview=Mock()
            process=SimpleNamespace(pid=123,poll=lambda:None)
            with patch('scripts.humanoid_valve_lab_ui.subprocess.Popen',return_value=process) as spawn:
                panel.start_collection()
            command=spawn.call_args.args[0]
            self.assertTrue(command[1].endswith('collect_humanoid_valve_isaaclab.sh'))
            self.assertEqual(command[command.index('--num-envs')+1],'4')
            self.assertIn('--rgb',command);self.assertIn('--preview',command)
            self.assertNotIn('--tasks',command)
            self.assertNotIn('DISPLAY',spawn.call_args.kwargs['env'])
            panel._collect_log.close()

    def test_forced_terminal_preview_does_not_duplicate_training_rgb_timestamp(self):
        recorder=HumanoidValveRecorder.__new__(HumanoidValveRecorder)
        recorder.args=SimpleNamespace(rgb=True,preview=False)
        recorder.sim=SimpleNamespace(get_physics_step_count=lambda:8,render=Mock())
        recorder.camera=SimpleNamespace(read_rgb=lambda:np.zeros((1,4,4,3),np.uint8),
            paths=['/World/LivePreview/Camera_0'],intrinsics=[np.eye(3)],world_matrices=[np.eye(4)],
            pose_bridge=SimpleNamespace(pad_positions=lambda:np.zeros((1,2,3))))
        recorder.pending=[{'active':True}];recorder.records=[[{'q':np.zeros(50)}]]
        recorder.sources=[SimpleNamespace(writer=SimpleNamespace(origin=0),image=Mock())]
        recorder.rgb_indices=[[]];recorder.rgb_times=[[]]
        recorder.rgb_render_pads=[[]]
        recorder.executors=[SimpleNamespace(world=SimpleNamespace(current_time=8/240))]
        recorder.update_images();recorder.update_images(force=True)
        self.assertEqual(recorder.rgb_indices,[[0]])
        recorder.sources[0].image.assert_called_once()
        self.assertEqual(recorder.sources[0].image.call_args.args[3],round(8e9/240))


if __name__=='__main__':unittest.main()
