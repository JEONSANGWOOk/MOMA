import math
import unittest
from seer_control.panel_tray import slots,geometry,FIRST_SLOT,FLOOR_Z
from seer_control.geometry3d import transform,multiply
from seer_control.vacuum_panel_display import VacuumPanelDisplay

class TrayTests(unittest.TestCase):
    def test_centred_tray_equal_end_margins_and_number_three_anchor(self):
        from seer_control.panel_tray import TRAY_CENTER,TRAY_Y_MAX,TRAY_Y_MIN,POCKET_LENGTH,PLACEMENT_CENTER
        self.assertEqual(TRAY_CENTER,(-.115,0.))
        pockets=slots(transform());self.assertEqual([p['number'] for p in pockets],[1,2,3,4,5,6])
        third=next(p for p in pockets if p['number']==3)
        for axis in range(2):self.assertAlmostEqual(third['matrix'][axis][3],PLACEMENT_CENTER[axis])
        for upper,lower in zip(pockets[:3],pockets[3:]):
            top=TRAY_Y_MAX-(upper['matrix'][1][3]+POCKET_LENGTH/2)
            bottom=lower['matrix'][1][3]-POCKET_LENGTH/2-TRAY_Y_MIN
            self.assertAlmostEqual(top,bottom)
    def test_user_specified_550_by_360_and_180_by_90(self):
        from seer_control.panel_tray import TRAY_WIDTH,TRAY_DEPTH
        self.assertAlmostEqual(TRAY_WIDTH,.360)
        self.assertAlmostEqual(TRAY_DEPTH,.550)
        self.assertTrue(all(p['size']==(.180,.090) for p in slots(transform())))
    def test_six_pockets_first_matches_configured_anchor(self):
        s=slots(transform());self.assertEqual(len(s),6)
        self.assertEqual(len(set(p['id'] for p in s)),6)
        self.assertAlmostEqual(s[2]['matrix'][0][3],FIRST_SLOT[0])
        self.assertAlmostEqual(s[2]['matrix'][1][3],FIRST_SLOT[1])
        self.assertEqual(sum(name.startswith('pocket-') for name,*_ in geometry()),6)
    def test_off_places_on_tray_and_follows_amr_without_following_arm(self):
        s=slots(transform());v=VacuumPanelDisplay();size=(.16,.09,.012);initial=transform((5,5,1))
        cup=multiply(s[2]['matrix'],transform((0,0,.012),(math.pi,0,0)))
        v.update(True,cup,initial,size,.05,supports=s)
        result=v.update(False,cup,initial,size,.05,supports=s)
        self.assertEqual(v.support_id,s[2]['id']);self.assertFalse(v.falling)
        self.assertAlmostEqual(result[2][3],FLOOR_Z+.006)
        moved=slots(transform((1,2,0)))
        result=v.update(False,transform((9,9,9)),initial,size,.05,supports=moved)
        self.assertAlmostEqual(result[0][3],FIRST_SLOT[0]+1)
        self.assertAlmostEqual(result[1][3],FIRST_SLOT[1]+2)
    def test_vacuum_on_dwell_does_not_fake_release(self):
        s=slots(transform());v=VacuumPanelDisplay();cup=multiply(s[2]['matrix'],transform((0,0,.012),(math.pi,0,0)))
        for i in range(25):v.update(True,cup,transform((5,5,1)),(.16,.09,.012),.05,supports=s)
        self.assertTrue(v.attached);self.assertIsNone(v.support_id)
    def test_remote_release_does_not_teleport_into_tray(self):
        s=slots(transform());v=VacuumPanelDisplay();cup=transform((3,3,1));initial=transform((5,5,1))
        v.update(True,cup,initial,(.16,.09,.012),.05,supports=s)
        result=v.update(False,cup,initial,(.16,.09,.012),.05,supports=s)
        self.assertIsNone(v.support_id);self.assertTrue(v.falling);self.assertAlmostEqual(result[0][3],3)
