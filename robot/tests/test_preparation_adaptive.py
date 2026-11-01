"""Measured asymmetric starts and the complete retained no-lowering contract."""
import math
from pathlib import Path
import sys
import time
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app_planner_fixture import plan
from arm_model import Model, RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED
from preparation_geometry import Envelope, normalization_reference
from preparation_kinematics import validate, all_tips, transforms

MEASURED = np.array([
    -.02667498589, -.03960099816, .7748074532, -.001049280167,
    -.1701111794, .06606602669, -.05791342258,
    -.02816414833, .0008685588837, .4020555019, -.008921384811,
    1.173342705, -.0958211422, .06134676933])
HELD = np.array([
    -.0262914896, -.03730008006, .7748074532, -.001049280167,
    -.1701111794, .06606602669, -.05753195286,
    -.02624666691, .0001015663147, .402438879, -.008921384811,
    1.173726082, -.09505820274, .06134676933])


class AdaptiveLiftTests(unittest.TestCase):



    def test_reported_rejected_hold_has_a_complete_retimed_raise(self):
        model = Model()
        result = plan(dict(start=HELD.tolist(),
                           action=dict(kind="preparation_raise", model_id=model.id)), simulate=True)
        path = np.array(result["path"])
        preview = result["preparation_preview"]
        reference = preview["normalization"]
        # This is the exact right-gripper reference printed in the failure.
        self.assertAlmostEqual(-24.196109, reference["gripper_height_reference"]["right_gripper"]*1000, places=6)
        bounds = validate(model, Envelope(model), path, preview["limits"],
                          np.array(reference["tip_height_reference"]), minimum_grippers=reference["gripper_height_reference"])
        self.assertLessEqual(bounds["forward"], preview["limits"]["forward"]+1e-7)
        self.assertLessEqual(result["duration"], 600.)
        self.assertLessEqual(max(np.diff([0.]+preview["stages"])), 150.)
        self.assertEqual(14, path.shape[1])
        self.assertGreaterEqual(all_tips(model, path)[-1, :, 2].min(), .67)
        final = model.transforms(path[-1])
        self.assertGreaterEqual(min(final[side+"_e2"][2, 3] for side in ("left", "right")), .65)
        velocity = np.diff(path, axis=0)*RATE
        acceleration = np.diff(np.vstack((np.zeros((1, 14)), velocity, np.zeros((1, 14)))), axis=0)*RATE
        self.assertLessEqual(abs(velocity).max(), MAX_VEL+1e-5)
        self.assertLessEqual(abs(acceleration).max(), MAX_ACCEL+1e-4)
        self.assertLessEqual(np.linalg.norm(np.diff(all_tips(model, path), axis=0), axis=2).max()*RATE,
                             MAX_TIP_SPEED+1e-5)


if __name__ == "__main__":
    unittest.main()
