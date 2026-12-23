import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'rm_vision_manager'))
from rm_vision_manager.geometry import quaternion, multiply, base_rotation

class GeometryTest(unittest.TestCase):
    def test_base_and_encoder_rotation_reconstruct_odom_gimbal(self):
        for odom in ((.1,.2,.3), (0.,0.,-3.1), (.4,-.2,1.)):
            q = quaternion(*odom)
            relative = quaternion(0., -.2, .8)
            recovered = multiply(base_rotation(q, .8, .2), relative)
            for actual, expected in zip(recovered, q):
                self.assertAlmostEqual(actual, expected)
