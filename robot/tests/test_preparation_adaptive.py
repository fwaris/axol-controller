"""Measured asymmetric starts and the complete retained no-lowering contract."""
import math
from pathlib import Path
import sys
import time
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_planner import Model, plan, RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED
from preparation_planner import (Envelope, normalization_reference, cartesian_lift,
                                  gripper_jacobian, sampled_stages)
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
    def test_both_diagnostic_poses_and_nearby_variations_lift_without_lowering(self):
        model = Model()
        envelope = Envelope(model)
        rng = np.random.default_rng(173)
        cases = [MEASURED, HELD, np.zeros(14)]
        for index in range(24):
            amplitude = math.radians(.2 if index < 12 else 1.)
            seed = MEASURED if index % 2 else HELD
            cases.append(np.clip(seed+rng.uniform(-amplitude, amplitude, 14),
                                 model.limits[:, 0], model.limits[:, 1]))
        for index, measured in enumerate(cases):
            with self.subTest(index=index):
                start, _, minimum, bottoms, _ = normalization_reference(model, envelope, measured)
                points = cartesian_lift(model, start, .04, 4., time.monotonic()+15.)
                rows = sampled_stages(points)
                validate(model, envelope, rows,
                         dict(forward=envelope.bounds(start)[3]+.02, side=.98, rear=.88, floor=-1.5e-8),
                         minimum_tips=minimum, minimum_grippers=bottoms)
                initial = model.transforms(start)
                for side in ("left", "right"):
                    frames = transforms(model, np.array(points))[side+"_gripper"]
                    np.testing.assert_allclose(frames[:, :3, :3],
                                               np.broadcast_to(initial[side+"_gripper"][:3, :3], frames[:, :3, :3].shape),
                                               atol=1e-9, rtol=0.)
                    np.testing.assert_allclose(frames[:, 0, 3], initial[side+"_gripper"][0, 3], atol=1e-9, rtol=0.)
                    self.assertAlmostEqual(.04, frames[-1, 2, 3]-frames[0, 2, 3], places=9)
                # Continuously sampled segments, not only the Cartesian knots.
                self.assertTrue(np.all(all_tips(model, rows)[:, :, 2] >= minimum-1e-6))

    def test_world_jacobian_matches_fk_in_native_order_for_both_arms(self):
        model = Model()
        start, _ = model.planning_pose(MEASURED, "start")
        for side, offset in (("left", 0), ("right", 7)):
            pose, jacobian = gripper_jacobian(model, start, side)
            for local in range(7):
                perturbed = start.copy()
                perturbed[offset+local] += 1e-6
                after = model.transforms(perturbed)[side+"_gripper"]
                angular = sum(np.cross(pose[:3, k], after[:3, k]) for k in range(3))/(2e-6)
                numerical = np.r_[(after[:3, 3]-pose[:3, 3])/1e-6, angular*.2]
                np.testing.assert_allclose(jacobian[:, local], numerical, atol=5e-7, rtol=0.)

    def test_adaptive_solver_obeys_the_existing_search_deadline(self):
        model = Model()
        with self.assertRaisesRegex(TimeoutError, "120-second numerical budget"):
            cartesian_lift(model, np.zeros(14), .04, 4., time.monotonic()-1.)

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
