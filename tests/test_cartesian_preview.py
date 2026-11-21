import math
import unittest
from seer_control.geometry3d import transform
from seer_control.cartesian_preview import straight_poses

class CartesianPreviewTests(unittest.TestCase):
 def test_horizontal_transition_holds_height_during_rotation(self):
  a=transform((0,0,1.2));b=transform((.3,.2,1.2),(math.pi,0,.8))
  poses=list(straight_poses(a,b))
  for m in poses:
   self.assertAlmostEqual(m[2][3],1.2)
   self.assertAlmostEqual(m[1][3],m[0][3]*2/3)
  self.assertAlmostEqual(poses[-1][0][0],b[0][0])
 def test_vertical_transition_is_monotone_without_overshoot(self):
  poses=list(straight_poses(transform((0,0,.5)),transform((.3,0,.7))))
  zs=[m[2][3] for m in poses];self.assertEqual(zs,sorted(zs));self.assertLessEqual(max(zs),.7)
