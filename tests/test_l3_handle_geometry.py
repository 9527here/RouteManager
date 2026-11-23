"""下把手分件保留表面，夹持点在把手末端一侧并从两侧夹，不跨圆盘上下夹。"""
import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from l3_grasp_geometry import (axial_handle_split,centered_handle_profile,
                               clip_plane,handle_frame,lower_handle_profile)
class Geometry(unittest.TestCase):
    def test_triangle_partition_preserves_surface_area(self):
        v=np.array([[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]);f=np.array([[0,1,2]])
        def area(v,f):return sum(np.linalg.norm(np.cross(v[t[1]]-v[t[0]],v[t[2]]-v[t[0]]))/2 for t in f)
        a,b=clip_plane(v,f,[0,1,0],.4,True);c,d=clip_plane(v,f,[0,1,0],.4,False)
        self.assertAlmostEqual(area(a,b)+area(c,d),.5);self.assertTrue(np.all(a[:,1]>=.4-1e-9));self.assertTrue(np.all(c[:,1]<=.4+1e-9))
    def test_side_grasp_axes_follow_angled_handle(self):
        # 一根倾斜下把手，不能把世界水平当成唯一夹持方向。
        down=np.array([0.,.4,-.916515]);down/=np.linalg.norm(down);jaw=np.cross([1.,0.,0.],down)
        points=np.array([down*t+jaw*w+np.array([x,0,0])for t in [.014,.025]for w in [-.002,.002]for x in [0.,.008]])
        d,j,r=handle_frame(points);self.assertGreater(d@down,.99);self.assertAlmostEqual(d@j,0.,places=7)
        profile=lower_handle_profile(points);self.assertLessEqual(profile['width_mm'],4.01)
        self.assertGreater(profile['point']@d,np.max(points@d))
    def test_centered_handle_target_is_on_rotary_axis(self):
        down=np.array([0.,.4,-.916515]);down/=np.linalg.norm(down);jaw=np.cross([1.,0.,0.],down)
        points=np.array([down*t+jaw*w+np.array([x,0,0])for t in [-.012,.022]for w in [-.003,.003]for x in [.007,.015]])
        profile=centered_handle_profile(points)
        self.assertAlmostEqual(float(profile['point']@down),0.,places=9)
        self.assertAlmostEqual(float(profile['point']@jaw),0.,places=9)
        self.assertAlmostEqual(profile['width_mm'],6.,places=5)
        self.assertAlmostEqual(profile['point'][0],.010,places=9)
    def test_axial_split_requires_a_real_gap(self):
        points=np.array([[x,y,z]for x in [-.009,-.003,.003,.011,.015]
                         for y in [-.003,.003]for z in [-.012,-.004,.004,.022]])
        report=axial_handle_split(points)
        self.assertAlmostEqual(report['split_m'],.007,places=9)
        self.assertAlmostEqual(report['gap_m'],.008,places=9)
        dense=np.array([[x,y,z]for x in np.linspace(0.,.01,11)for y in [-1.,1.]for z in [-1.,1.]])
        with self.assertRaisesRegex(ValueError,'分界'):axial_handle_split(dense)
if __name__=='__main__':unittest.main()
