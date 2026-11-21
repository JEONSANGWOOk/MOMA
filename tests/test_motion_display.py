import math
import unittest
from seer_control.motion_display import MotionDisplay

class MotionDisplayTests(unittest.TestCase):
    def test_bounded_convergence_and_no_overshoot(self):
        f=MotionDisplay();f.update({'x':0},0)
        first=f.update({'x':.5},.033)['x']
        self.assertGreater(first,0);self.assertLess(first,.5)
        for i in range(2,21):value=f.update({'x':.5},i*.033)['x']
        self.assertAlmostEqual(value,.5,places=3)
    def test_heading_wrap_takes_short_arc(self):
        f=MotionDisplay();f.update({'theta':math.radians(179)},0)
        value=f.update({'theta':math.radians(-179)},.033,angular=('theta',))['theta']
        self.assertLess(abs(value-math.pi),.03)
    def test_relocation_gap_and_context_reset(self):
        f=MotionDisplay();f.update({'x':0},0,'a')
        self.assertEqual(f.update({'x':5},.033,'a')['x'],5)
        self.assertEqual(f.update({'x':5.1},1,'a')['x'],5.1)
        self.assertEqual(f.update({'x':5.2},1.033,'b')['x'],5.2)

class SDKJointTimelineTests(unittest.TestCase):
    def test_interpolates_timestamped_sdk_joints_without_prediction(self):
        from seer_control.motion_display import JointTimeline
        h=JointTimeline();names=['J'+str(i) for i in range(1,7)]
        h.update(names,[0.]*6,1.,1.,'sdk')
        result=h.update(names,[1.]*6,1.05,1.08,'sdk')
        self.assertAlmostEqual(result['J1'],.5)
        result=h.update(names,[1.]*6,1.05,1.2,'sdk')
        self.assertEqual(result['J1'],1.);self.assertEqual(len(h.samples),2)
    def test_stale_invalid_or_changed_session_does_not_blend_old_pose(self):
        from seer_control.motion_display import JointTimeline
        h=JointTimeline();names=list('abcdef')
        h.update(names,[0.]*6,1.,1.,'old')
        self.assertEqual(h.update(names,[1.]*6,1.,2.,'old'),{})
        result=h.update(names,[2.]*6,2.,2.,'new')
        self.assertEqual(result['a'],2.);self.assertEqual(len(h.samples),1)
        self.assertEqual(h.update(names,[float('nan')]*6,2.,2.,'new'),{})
