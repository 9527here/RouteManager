"""工位切换不得对运动学锚点写速度。"""
import unittest
from scripts.workcell_valve_switch import _dynamic_body_indices


class ValveSwitchVelocityTest(unittest.TestCase):
    def test_only_dynamic_bodies_receive_velocity(self):
        paths = ['/a/Mount', '/a/Valve', '/b/Mount', '/b/Wheel']
        self.assertEqual(_dynamic_body_indices(paths, {'/a/Mount','/b/Mount'}).tolist(), [1, 3])

    def test_all_kinematic_yields_no_velocity_writes(self):
        self.assertEqual(_dynamic_body_indices(['/a','/b'], {'/a','/b'}).tolist(), [])


if __name__ == '__main__':
    unittest.main()
