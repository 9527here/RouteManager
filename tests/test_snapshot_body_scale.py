"""缩放后的碰撞形状须与原生米制刚体帧保持相同世界尺寸。"""
import importlib.util
from pathlib import Path
import unittest
import numpy as np
p=Path(__file__).parents[1]/'scripts/scene/snapshot_collision_scene.py'
spec=importlib.util.spec_from_file_location('capture_scene',p);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class BodyScale(unittest.TestCase):
    def test_centimetre_actor_matches_world_geometry(self):
        body=np.diag([.01,.01,.01,1.]);body[:3,3]=[2.6,-2.1,.9]
        local=np.eye(4);local[:3,3]=[3.,4.,5.]
        shape=body@local
        rigid=np.eye(4);rigid[:3,3]=body[:3,3]
        np.testing.assert_allclose(rigid@m._shape_in_body(body,shape),shape,atol=1e-14)
    def test_rotated_nonuniform_scale_preserves_geometry(self):
        rigid=np.eye(4);rigid[:3,:3]=[[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]];rigid[:3,3]=[1.,2.,3.]
        body=rigid@np.diag([.001,.002,.003,1.])
        shape=body@np.array([[1.,0.,0.,2.],[0.,1.,0.,3.],[0.,0.,1.,4.],[0.,0.,0.,1.]])
        np.testing.assert_allclose(rigid@m._shape_in_body(body,shape),shape,atol=1e-14)
    def test_invalid_scale_rejected(self):
        body=np.eye(4);body[1,1]=0.
        with self.assertRaises(ValueError):m._shape_in_body(body,np.eye(4))
if __name__=='__main__':unittest.main()
