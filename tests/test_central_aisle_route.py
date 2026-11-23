"""长侧向路线优先走通道，当前在柜边也能规划先退离的三段路线。"""
import sys,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from asset_approach import AssetApproach
class Aisle(unittest.TestCase):
    def make(self,edge=lambda a,b,**k:True):
        a=AssetApproach.__new__(AssetApproach);a.state={};a.profile={'steering_trajectory_speed_rad_s':1.2,'max_linear_speed_m_s':.25}
        a.narrow=SimpleNamespace(q=np.zeros(4),steer_indices=[0,1,2,3]);a.geometry=SimpleNamespace(edge=edge)
        a._axis_targets=lambda axis:np.full(4,np.pi/2 if axis else 0.)
        a._verify_steering=lambda *args:{'safe':True}
        a.executor=SimpleNamespace(_get_swerve_model=lambda:SimpleNamespace(modules=[SimpleNamespace(steering_max_velocity_rad_s=3.)]*4))
        return a
    def test_from_origin_stays_in_aisle_before_approaching_panel(self):
        a=self.make();points,axes=a.transit_route(np.zeros(3),np.array([2.3,6.,0.]))
        self.assertEqual(axes,[1,0]);self.assertAlmostEqual(points[0][0],0.)
    def test_blocked_cabinet_side_uses_checked_exit_aisle_approach(self):
        edges=[]
        def edge(p,q,**kw):
            edges.append((p.copy(),q.copy()))
            return not (p[0]>1.5 and q[0]>1.5 and abs(q[1]-p[1])>1.)
        a=self.make(edge);points,axes=a.transit_route(np.array([2.3,2.7,0.]),np.array([2.32,6.3,0.]))
        self.assertEqual(axes,[0,1,0]);self.assertLessEqual(abs(points[0][0]),1.2)
        self.assertEqual(a.state['route_kind'],'central_aisle');self.assertTrue(edges)
    def test_navigation_checkpoints_keep_axes_and_exact_final_goal(self):
        a=self.make();a.state['source']='l3';a.waypoints=[np.array([0.,3.2,0.]),np.array([2.3,3.2,0.])];a.waypoint_axes=[1,0]
        a._split_navigation_legs(np.zeros(3));previous=np.zeros(3)
        for goal,axis in zip(a.waypoints,a.waypoint_axes):
            self.assertLessEqual(np.linalg.norm(goal[:2]-previous[:2]),.800001)
            self.assertAlmostEqual(goal[1-axis]-previous[1-axis],0.)
            previous=goal
        np.testing.assert_array_equal(a.waypoints[-1],[2.3,3.2,0.])

    def test_short_manual_lateral_motion_never_adds_forward_leg(self):
        a=self.make();points,axes=a.transit_route(np.array([2.3,6.,0.]),np.array([2.3,6.1,0.]))
        self.assertEqual(axes,[1]);self.assertEqual(len(points),1)
if __name__=='__main__':unittest.main()
