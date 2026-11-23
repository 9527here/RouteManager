"""CUDA控制数学与数据边界离线回归；真实接触另由原生运行验收。"""
from _bootstrap import ROOT
import json
import unittest
import tempfile
from unittest.mock import Mock,patch
from types import SimpleNamespace
import numpy as np
import torch
import arm_kin
from humanoid_valve_gpu_control import BatchedIK,MechanicalHold
from humanoid_valve_gpu_views import BatchReadback,RowHostView,DeviceStepCache,CombinedRigidView
from valve_safety import relative_motion_distance_bound


class Kinematics(unittest.TestCase):
    def test_batched_tcp_jacobian_matches_independent_urdf_finite_difference(self):
        config=json.loads((ROOT/'config.json').read_text())
        path=config['robot']['presets']['v3_ctag2f120_rm65']['urdf_path']
        chain=arm_kin.load_chain(path,'right_arm_base_link','right_gripper_base_link')
        limits=arm_kin.joint_limits(chain);solver=BatchedIK(chain,limits,'cpu')
        q=np.array([.1,-.3,.8,.2,.6,-.2],np.float32)
        batch=torch.tensor(np.stack([q,q+.01]))
        R=torch.eye(3).expand(2,3,3);p=torch.zeros((2,3));offset=torch.tensor([[.01,0,.12]]*2)
        tcp,rotation,J=solver.forward(batch,R,p,offset)
        for i in range(2):
            a=batch[i].numpy().astype(float);r,t=arm_kin.fk(chain,a);expected=t+r@offset[i].numpy()
            np.testing.assert_allclose(tcp[i],expected,atol=2e-7)
            for j in range(6):
                changed=a.copy();changed[j]+=1e-5;rn,tn=arm_kin.fk(chain,changed)
                numeric=(tn+rn@offset[i].numpy()-expected)/1e-5
                np.testing.assert_allclose(J[i,:3,j],numeric,atol=8e-6)


class Hold(unittest.TestCase):
    def test_per_step_oscillation_is_not_hidden_by_four_step_mean(self):
        q=torch.zeros((4,12));p=torch.zeros((4,2,3));R=torch.eye(3).expand(4,2,3,3).clone()
        h=MechanicalHold(q,p,R,1/240)
        for i in range(100):
            sample=q.clone();sample[0,0]=.001 if i%2 else -.001
            qualified=h.update(sample,p,R,torch.ones(4,dtype=torch.bool))
        self.assertFalse(qualified[0]);self.assertTrue(bool(qualified[1:].all()))
        h.update(q,p,R,torch.zeros(4,dtype=torch.bool));self.assertFalse(bool(h.qualified.any()))


class Readback(unittest.TestCase):
    def test_render_validation_clears_rigid_pose_cache_even_without_tick_change(self):
        tick=[0];links=torch.tensor([[[0.,0.,0.,0.,0.,0.,1.]]]);body=torch.tensor([[1.,0.,0.,0.,0.,0.,1.]])
        sim=SimpleNamespace(get_physics_step_count=lambda:tick[0])
        raw=SimpleNamespace(link_paths=[['/Robot/base']],get_dof_positions=lambda:torch.zeros((1,1)),get_link_transforms=lambda:links)
        native=SimpleNamespace(create_rigid_body_view=lambda paths:SimpleNamespace(prim_paths=['/Valve'],get_transforms=lambda:body))
        art=DeviceStepCache(sim,raw);combined=CombinedRigidView(native,art,['/Robot/base','/Valve'],sim)
        before=combined.get_transforms().copy();body[0,0]=2.
        self.assertEqual(combined.get_transforms()[1,0],1.)
        BatchReadback(sim,art).clear()
        after=combined.get_transforms();self.assertEqual(after[1,0],2.)
        self.assertFalse(np.array_equal(before,after))

    def test_rows_share_one_fresh_read_and_targets_invalidate_separately(self):
        tick=[0];calls={'q':0,'target':0};target=torch.ones((4,50))
        def q():calls['q']+=1;return torch.zeros((4,50))
        def commands():calls['target']+=1;return target
        native=SimpleNamespace(get_dof_positions=q,get_dof_position_targets=commands)
        pool=BatchReadback(SimpleNamespace(get_physics_step_count=lambda:tick[0]),native)
        rows=[RowHostView(pool,i)for i in range(4)]
        for row in rows:row.get_dof_positions();row.get_dof_position_targets()
        self.assertEqual(calls,{'q':1,'target':1})
        target[2,3]=.2;pool.commands_changed()
        self.assertAlmostEqual(float(rows[2].get_dof_position_targets()[0,3]),.2,places=6)
        rows[0].get_dof_positions();self.assertEqual(calls,{'q':1,'target':2})
        tick[0]+=1;rows[3].get_dof_positions();self.assertEqual(calls['q'],2)
        pool.clear();rows[0].get_dof_positions();self.assertEqual(calls['q'],3)


class ConvexCertificates(unittest.TestCase):
    def test_signed_distance_lower_bound_including_penetration_and_common_motion(self):
        import coal,itertools
        from scipy.spatial.transform import Rotation
        rng=np.random.default_rng(211)
        a=coal.Box(.06,.04,.08);b=coal.Box(.05,.05,.09)
        corners=np.array(list(itertools.product([-.03,.03],[-.02,.02],[-.04,.04])))
        request=coal.DistanceRequest();request.enable_signed_distance=True
        for gap in (-.01,.003,.07):
            oldR=np.eye(3);oldp=np.array([.055+gap,0.,0.]);Rb=np.eye(3);pb=np.zeros(3)
            exact=coal.distance(a,coal.Transform3s(oldR,oldp),b,coal.Transform3s(Rb,pb),request,coal.DistanceResult())
            reference=(corners@oldR.T+oldp-pb)@Rb
            for _ in range(12):
                common=Rotation.from_rotvec(rng.normal(0,.6,3)).as_matrix();origin=rng.normal(size=3)
                moved=Rotation.from_rotvec(rng.normal(0,.002,3)).as_matrix();delta=rng.normal(0,.0002,3)
                Ra=common@moved;pa=common@(oldp+delta)+origin;Rbc=common;pbnew=origin
                points=(corners@Ra.T+pa-pbnew)@Rbc
                bound=relative_motion_distance_bound(np.array([exact]),reference[None],points[None],4e-6)[0]
                measured=coal.distance(a,coal.Transform3s(Ra,pa),b,coal.Transform3s(Rbc,pbnew),request,coal.DistanceResult())
                self.assertLessEqual(bound,measured+1e-7)


class GPUUIRouting(unittest.TestCase):
    def test_gpu_selection_launches_cuda_batch_without_touching_desktop_world(self):
        from scripts.humanoid_valve_lab_ui import HumanoidValveBatchUI
        panel=HumanoidValveBatchUI.__new__(HumanoidValveBatchUI)
        panel.executor=SimpleNamespace(_l3_station=None);panel._ensure_actions()
        panel._show_collection_progress=Mock();panel._show_collection_preview=Mock();panel._refresh_actions=Mock()
        panel._collect_gpu_model=SimpleNamespace(get_value_as_bool=lambda:True)
        panel._collect_rgb_model=SimpleNamespace(get_value_as_bool=lambda:True)
        panel._collect_preview_model=SimpleNamespace(get_value_as_bool=lambda:True)
        with tempfile.TemporaryDirectory()as directory:
            panel._collect_output_model=SimpleNamespace(get_value_as_string=lambda:directory)
            process=SimpleNamespace(pid=123,poll=lambda:None)
            with patch('scripts.humanoid_valve_lab_ui.subprocess.Popen',return_value=process)as spawn:panel.start_collection()
            command=spawn.call_args.args[0]
            self.assertEqual(command[command.index('--device')+1],'cuda:0')
            self.assertEqual(command[command.index('--controller')+1],'gpu')
            self.assertEqual(command[command.index('--num-envs')+1],'4')
            panel._collect_log.close()


if __name__=='__main__':unittest.main()
