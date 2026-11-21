import unittest
from unittest.mock import patch
from seer_control.repeat_localization import alignment_checker

class AlignmentTests(unittest.TestCase):
    def test_original_cloud_matching_without_shift_or_mutation(self):
        cloud=[(i*.04,0.) for i in range(200)];saved=list(cloud);check=alignment_checker(cloud,[])
        with patch('seer_control.live.extract_laser_scans',return_value=[{'points':cloud}]):
            self.assertEqual(check({'x':0,'y':0,'angle':0}),[1.])
        self.assertEqual(cloud,saved)
    def test_each_lidar_must_match_not_just_merged_cloud(self):
        cloud=[(i*.04,0.) for i in range(200)];check=alignment_checker(cloud,[])
        with patch('seer_control.live.extract_laser_scans',return_value=[{'points':cloud},{'points':[(x,2) for x,y in cloud]}]):
            with self.assertRaises(ValueError):check({'x':0,'y':0,'angle':0})
    def test_missing_scan_or_map_blocks(self):
        with self.assertRaises(ValueError):alignment_checker([],[])
        check=alignment_checker([(i*.04,0.) for i in range(200)],[])
        with patch('seer_control.live.extract_laser_scans',return_value=[]):
            with self.assertRaises(ValueError):check({'x':0,'y':0,'angle':0})
