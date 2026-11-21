import importlib.util
import unittest
from pathlib import Path
from seer_control.geometry3d import transform,point

spec=importlib.util.spec_from_file_location('hinge_test',Path(__file__).resolve().parents[1]/'tools/isaac_mirror/hinge_interpolation.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

class HingeInterpolationTests(unittest.TestCase):
    def test_fixed_pivot_does_not_slide_between_samples(self):
        pivot=(-.3257,-.8891,0.);hinge=transform(pivot);rest=transform(tuple(-v for v in pivot))
        for angle in (0,-8,-16,-30,-60,-120):
            matrix=module.compose(hinge,angle,rest)
            for actual,expected in zip(point(matrix,pivot),pivot):self.assertAlmostEqual(actual,expected)
    def test_world_hinge_and_leaf_are_composed_at_same_angle(self):
        hinge=transform((2,3,1),(0,0,.5));rest=transform((.3,.9,0))
        a=module.compose(hinge,-40,rest)
        self.assertEqual(len(a),4)
        # The rest-space hinge coordinate stays fixed in world coordinates.
        actual=point(a,(-.3,-.9,0))
        for x,y in zip(actual,(2,3,1)):self.assertAlmostEqual(x,y)
    def test_midpoint_contact_is_not_translation_lerp(self):
        p=(-.3257,-.8891,0);h=transform(p);rest=transform(tuple(-v for v in p))
        a=module.compose(h,0,rest);b=module.compose(h,-16,rest)
        true_mid=module.compose(h,-8,rest)
        # Old translation lerp has nonzero pivot drift at the same mid rotation.
        old=[list(row) for row in true_mid]
        for i in range(3):old[i][3]=(a[i][3]+b[i][3])/2
        old_p=point(old,p);new_p=point(true_mid,p)
        self.assertGreater(sum((x-y)**2 for x,y in zip(old_p,p)),1e-6)
        self.assertLess(sum((x-y)**2 for x,y in zip(new_p,p)),1e-20)
