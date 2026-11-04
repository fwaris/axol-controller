import unittest
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from video_stream import Congestion
class CongestionTests(unittest.TestCase):
    def test_drops_cadence_and_requires_sustained_recovery(self):
        tuner=Congestion()
        self.assertEqual(10,tuner.fps)
        self.assertEqual(5,tuner.update(.7,0))
        self.assertEqual(5,tuner.update(.1,1))
        self.assertEqual(5,tuner.update(.1,5))
        self.assertEqual(10,tuner.update(.1,6))
        self.assertEqual(5,tuner.update(.8,7))
