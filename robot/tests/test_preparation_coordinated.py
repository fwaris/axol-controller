"""Regression cases for coordinated preparation; no hardware interface."""
import json
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app_planner_fixture import plan
from arm_model import Model, RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED
from preparation_geometry import Envelope, normalization_reference, gripper_bottoms
from sdk_collision import sdk_validate
from preparation_kinematics import ClearanceError, validate, all_tips, transforms

MEASURED = np.array([
    -0.0262914896, -0.02694585919, 0.7748074532, -0.001049280167,
    -0.1701111794, 0.06606602669, -0.05562460423,
    -0.01359152794, -0.002582848072, 0.4039728642, -0.008154392242,
    1.173726082, -0.09009897709, 0.06134676933])


class MeasuredPreparationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = Model()
        cls.result = plan(dict(start=MEASURED.tolist(),
                               action=dict(kind="preparation_raise", model_id=cls.model.id)),
                          simulate=True)

    def test_exact_reported_start_has_a_complete_bounded_coordinated_route(self):
        result, model = self.result, self.model
        path = np.array(result["path"])
        preview = result["preparation_preview"]
        self.assertEqual(14, path.shape[1])
        self.assertEqual(33, len(preview["links"]))
        self.assertLessEqual(result["duration"], 600.)
        self.assertTrue(np.all(path <= model.limits[:, 1] + 1e-5))
        self.assertTrue(np.all(path >= model.limits[:, 0] - 1e-5))
        initial = preview["normalization"]
        np.testing.assert_array_equal(MEASURED, initial["measured_start"])
        measured_tips = np.array(model.tips(MEASURED))[:, 2]
        bounded_tips = np.array(model.tips(path[0]))[:, 2]
        np.testing.assert_allclose(initial["tip_height_reference"],
                                   np.minimum(measured_tips, bounded_tips), atol=1e-12)
        heights = all_tips(model, path)[:, :, 2]
        self.assertTrue(np.all(heights >= np.array(initial["tip_height_reference"]) - 1e-6))
        # Independent scalar FK/corner transforms throughout the trajectory.
        for q in path[::17]:
            for name, bottom in gripper_bottoms(model, Envelope(model), q).items():
                self.assertGreaterEqual(bottom, initial["gripper_height_reference"][name] - 1e-6)
        tips = np.array(model.tips(path[-1]))
        self.assertGreaterEqual(tips[:, 2].min(), .67)
        frames = model.transforms(path[-1])
        self.assertGreaterEqual(min(frames[s+"_e2"][2, 3] for s in ("left", "right")), .65)
        self.assertLessEqual(preview["bounds"]["forward"], preview["limits"]["forward"] + 1e-7)
        self.assertLessEqual(max(preview["bounds"]["left"], preview["bounds"]["right"]), .98 + 1e-7)
        self.assertLessEqual(preview["bounds"]["rear"], .88 + 1e-7)
        velocity = np.diff(path, axis=0)*RATE
        acceleration = np.diff(np.vstack((np.zeros((1, 14)), velocity,
                                         np.zeros((1, 14)))), axis=0)*RATE
        self.assertLessEqual(abs(velocity).max(), MAX_VEL + 1e-5)
        self.assertLessEqual(abs(acceleration).max(), MAX_ACCEL + 1e-4)
        self.assertLessEqual(np.linalg.norm(np.diff(all_tips(model, path), axis=0),
                                           axis=2).max()*RATE, MAX_TIP_SPEED + 1e-5)
        stages = preview["stages"]
        self.assertLessEqual(max(np.diff([0.] + stages)), 150.)
        first = path[round(stages[0]*RATE)] - path[0]
        self.assertGreaterEqual(np.count_nonzero(abs(first) > 1e-7), 3)

    def test_encoder_reference_is_explicit_and_does_not_expand_command_limits(self):
        model = self.model
        start, span, minimum, bottoms, metadata = normalization_reference(model, Envelope(model), MEASURED)
        self.assertEqual(0., start[3])
        self.assertAlmostEqual(-.007683398574570566,
                               metadata["tip_height_change_mm"][0], places=9)
        self.assertEqual("left_elbow", metadata["boundary_adjustments"][0]["joint"])
        with self.assertRaisesRegex(ValueError, "Joint limit exceeded"):
            bad = MEASURED.copy()
            bad[3] = -math.radians(.201)
            normalization_reference(model, Envelope(model), bad)
        # Input uncertainty is not permission to command the original illegal value.
        with self.assertRaisesRegex(ClearanceError, "joint limit"):
            validate(model, Envelope(model), np.array([MEASURED]),
                     dict(forward=10., side=10., rear=10.))

    def test_open_gripper_dip_is_rejected_even_without_a_tip_height_constraint(self):
        model = self.model
        q, _, _, bottoms, _ = normalization_reference(model, Envelope(model), MEASURED)
        envelope = Envelope(model)
        dipping = None
        for index in range(14):
            for sign in (-1, 1):
                candidate = q.copy()
                candidate[index] += sign*math.radians(.1)
                if np.any(candidate < model.limits[:, 0]) or np.any(candidate > model.limits[:, 1]):
                    continue
                low = gripper_bottoms(model, envelope, candidate)
                if any(low[name] < bottom - .00005 for name, bottom in bottoms.items()):
                    dipping = candidate
                    break
            if dipping is not None:
                break
        self.assertIsNotNone(dipping)
        with self.assertRaisesRegex(ClearanceError, "Gripper envelope lowered"):
            validate(model, envelope, np.array([q, dipping]),
                     dict(forward=10., side=10., rear=10.), minimum_grippers=bottoms)


class SdkDiagnosticTests(unittest.TestCase):
    def test_failure_identifies_pair_sample_and_unchanged_sdk_margin(self):
        jnp = types.ModuleType("jax.numpy")
        jnp.asarray, jnp.zeros = np.asarray, np.zeros
        jax = types.ModuleType("jax")
        jax.numpy = jnp
        jax.jit = lambda fn: fn
        jax.vmap = lambda fn: lambda rows: np.stack([fn(q) for q in rows])
        module = types.ModuleType("almond_axol.kinematics.model")
        module.collision_cost_params = lambda *args: (np.array([.025]), np.array([.025]))
        collision = types.SimpleNamespace(
            _geom_to_link_idx=np.array([0, 1]),
            active_idx_i=(0,), active_idx_j=(1,),
            link_names=("right_e1", "lift_plate"),
            compute_self_collision_distance=lambda robot, q: np.array([.03 if q[0] == 0 else .020]))
        solver = types.SimpleNamespace(robot=object(), robot_coll=collision,
                                       to_pyroki_order=lambda q: q)
        rows = np.zeros((2, 14))
        rows[1, 0] = .1
        modules = {"jax": jax, "jax.numpy": jnp, "almond_axol.kinematics.model": module}
        with patch.dict(sys.modules, modules), patch("sdk_collision._sdk_checker", None), \
                patch("sdk_collision._sdk_solver", None):
            with self.assertRaises(ClearanceError) as failure:
                sdk_validate(solver, rows)
        self.assertIn("right_e1/lift_plate at sample 1", str(failure.exception))
        self.assertIn("20.000 mm", str(failure.exception))
        self.assertIn("24.000 mm", str(failure.exception))

