# Offline regression for the recorded ready target; never opens hardware.
import json
import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app_planner_fixture import plan as plan_pose
from arm_model import Model
from native_actions import LINKS

ASSET = Path(__file__).resolve().parents[2] / "src/Axol.Client/Assets/training-ready-pose.json"

class RecordedReadyPoseTests(unittest.TestCase):
    def setUp(self):
        self.reference = json.loads(ASSET.read_text(encoding="utf-8"))
        self.model = Model()
        state = self.reference["native_state"]
        self.target = np.asarray(state[:7] + state[8:15])
        state = self.reference["baseline_state"]
        self.start = np.asarray(state[:7] + state[8:15])

    def test_recorded_pose_matches_model_limits_clearance_and_display_geometry(self):
        self.assertEqual(self.model.id, self.reference["model_id"])
        self.assertEqual((0, 352), (self.reference["episode_index"], self.reference["frame_index"]))
        self.model.validate(self.target)
        self.model.cross_arm_clearance(self.target)
        frames = self.model.transforms(self.target)
        tips = self.model.tips(self.target)
        expected = [frames[name][:3, 3].tolist() for name in LINKS[:8]] + [tips[0].tolist()]
        expected += [frames[name][:3, 3].tolist() for name in LINKS[8:]] + [tips[1].tolist()]
        np.testing.assert_allclose(expected, self.reference["links"], atol=1e-12)
        for index in (8, 17):
            self.assertGreater(self.reference["links"][index][2] - self.reference["baseline_links"][index][2], 0.5)
        for index in (3, 12):
            self.assertGreater(self.reference["links"][index][2] - self.reference["baseline_links"][index][2], 0.07)

    def test_existing_saved_pose_planner_reaches_recorded_target_in_simulation(self):
        plan = plan_pose({"start": self.start.tolist(),
                          "action": {"kind": "saved", "model_id": self.model.id, "target": self.target.tolist()}},
                         simulate=True)
        np.testing.assert_allclose(plan["target"], self.target, atol=1e-8)
        self.assertEqual(14, len(plan["path"][0]))
        self.assertGreater(plan["duration"], 0)
