"""Independent mesh clearance, correction binding, and robot acceptance regressions."""
from pathlib import Path
import copy
import json
import math
import sys
import unittest
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_model import Model
from preparation_kinematics import transforms
from tip_height import (VERSION, MARGIN, GEOMETRY_ID, height_floor, bind_height,
                        check_rows, check_frames, check_path, require_binding,
                        references, lows, lowest_arm_parts, verify_repair)

Q = np.array([-.6794567108, -.4794419408, .1808161736, 2.066818714, .04991650581,
              -.3234204054, -.1464158297, .7824311256, .1520181894, -.03717541695,
              -2.235766649, .02111840248, .08995747566, -.1858494282])
SLOTS = list(range(7)) + list(range(8, 15))
ROOT = Path(__file__).resolve().parents[2]
RETAINED = np.asarray(json.loads((ROOT / 'tests/Axol.Motion.Tests/preview-actions.json').read_text()))


def binding(height):
    return dict(minimum_tip_height=height, tip_height_version=VERSION,
                gripper_surface_margin=MARGIN, gripper_surface_geometry=GEOMETRY_ID)


class SurfaceClearanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = Model()

    def test_lowest_arm_readout_includes_both_grippers_and_elbows(self):
        parts = lowest_arm_parts(self.model, Q)
        self.assertEqual({'left', 'right'}, set(parts))
        checked = lows(self.model, self.model.transforms(Q))
        for side, part in parts.items():
            self.assertTrue(part['part'].startswith(side + '_'))
            self.assertLessEqual(part['height_m'], min(v for name, v in checked if name.startswith(side + '_')))
        self.assertEqual('left_finger_1', parts['left']['part'])
        self.assertAlmostEqual(.4449, parts['left']['height_m'], places=4)

    def test_surface_crosses_while_tip_center_clears_and_every_jaw_opening_is_bounded(self):
        before = Q.copy()
        self.assertGreater(self.model.tips(Q)[0][2], .46)
        check_rows(self.model, [Q], .43)
        with self.assertRaisesRegex(ValueError, r'left_finger_1 reaches 0.4449 m.*0.4610'):
            check_rows(self.model, [Q], .451)
        np.testing.assert_array_equal(before, Q)
        self.assertEqual(6, len(references(self.model.id)))

    def test_retained_step_18_matches_sdk_mesh_audit(self):
        values = dict(lows(self.model, transforms(self.model, RETAINED[18:19, SLOTS])))
        self.assertAlmostEqual(.43685513568327866, float(values['left_finger_1'][0]), places=9)
        with self.assertRaisesRegex(ValueError, 'left_finger_1'):
            check_path(self.model, RETAINED[18:19, SLOTS], .451)

    def test_geometry_and_protocol_are_strict(self):
        with self.assertRaisesRegex(ValueError, 'identity'):
            references('f' * 64)
        self.assertIsNone(height_floor({}))
        check_rows(self.model, [Q], None)
        for value in (True, float('nan'), float('inf'), -1., 2., '0.51'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                height_floor(dict(binding(.51), minimum_tip_height=value))
        for key, value in [('tip_height_version', 2), ('tip_height_version', True),
                           ('gripper_surface_margin', 0), ('gripper_surface_geometry', 'old')]:
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                height_floor(dict(binding(.51), **{key: value}))
        self.assertEqual(.51, height_floor(binding(.51)))

    def test_plan_cannot_omit_or_change_any_binding(self):
        source = binding(.451)
        require_binding(dict(source), source)
        self.assertEqual(source, bind_height({}, source))
        for key in source:
            plan = dict(source)
            plan.pop(key)
            with self.subTest(key=key), self.assertRaises(ValueError):
                require_binding(plan, source)
        with self.assertRaises(ValueError):
            require_binding(binding(.45), source)

    def test_interior_dip_is_rejected_even_if_endpoints_clear(self):
        a, b = Q.copy(), Q.copy()
        a[6], b[6] = -.2, .2
        actual = transforms
        def dipping(model, rows):
            frames = actual(model, rows)
            frames['left_gripper'][:, 2, 3] += np.asarray(rows)[:, 6] ** 2
            return frames
        with patch('preparation_kinematics.transforms', side_effect=dipping):
            check_rows(self.model, [a, b], .451)
            with self.assertRaisesRegex(ValueError, 'Scene height clearance'):
                check_path(self.model, [a, b], .451)

    def test_elbow_dip_rejects_path_even_with_clear_grippers(self):
        a, b = Q.copy(), Q.copy()
        a[6], b[6] = -.5, .5

        def dipping(model, rows):
            # Isolate the elbow dip from the wrist-dependent gripper geometry.
            frames = {name: np.repeat(frame, len(rows), axis=0)
                      for name, frame in transforms(model, Q[None, :]).items()}
            frames['left_e2'][:, 2, 3] = .35 + .6 * np.abs(np.asarray(rows)[:, 6])
            return frames

        with patch('preparation_kinematics.transforms', side_effect=dipping):
            check_rows(self.model, [a, b], .43)
            with self.assertRaisesRegex(ValueError, r'left_elbow reaches .* requires 0.4400'):
                check_path(self.model, [a, b], .43)

    def test_fsharp_repair_is_independently_accepted_with_full_path_guard(self):
        from app_planner_fixture import plan
        start = RETAINED[0].copy()
        start[[7, 15]] = np.clip(start[[7, 15]], 0, 1)
        action = dict(kind='task_policy', state=start.tolist(), actions=RETAINED.tolist(),
                      operator_direct=True, operator_token='00000000-0000-0000-0000-000000000001',
                      run_id='00000000-0000-0000-0000-000000000002',
                      observation_id='00000000-0000-0000-0000-000000000003',
                      table_mode='model_led', task_execution_policy='bounded_prefix_v1',
                      joint_target_policy='range_margin_10pct_v1', continuity_version=1,
                      observation_budget=dict(version=1, age_seconds=0., force_prefix=False),
                      latency_budget=1., **binding(.451))
        result = plan(dict(start=start[SLOTS].tolist(), action=action), True)
        self.assertEqual(32, result['surface_repair']['accepted_steps'])
        projected = RETAINED.copy()
        projected[:, [7, 15]] = np.clip(projected[:, [7, 15]], 0, 1)
        repaired = verify_repair(self.model, projected, result, .451)
        self.assertGreaterEqual(min(float(np.min(h)) for _, h in lows(self.model, transforms(self.model, repaired[:, SLOTS]))), .461 - 1e-9)
        check_path(self.model, result['path'], .451)
        # A changed jaw order or unbounded translation cannot hide behind a new digest.
        bad = copy.deepcopy(result)
        bad['surface_repair']['rows'][18][7] += .01
        with self.assertRaisesRegex(ValueError, 'gripper ordering'):
            verify_repair(self.model, projected, bad, .451)
        bad = copy.deepcopy(result)
        bad['surface_repair']['rows'][18][0] += .2
        with self.assertRaises(ValueError):
            verify_repair(self.model, projected, bad, .451)

    def test_low_predicted_elbow_is_repaired_before_the_task_moves(self):
        from app_planner_fixture import plan
        from preparation_geometry import default_pose_target
        from tip_height import elbow_lows, gripper_lows

        # Preserve the captured asymmetric low-elbow case independently of preset edits.
        fixture=json.loads((Path(__file__).resolve().parents[2]/'tests/Axol.Motion.Tests/table-ready-asymmetric-starts.json').read_text(encoding='utf-8'))[self.model.id]
        standard=np.asarray(fixture['table']);wide=np.asarray(fixture['splayed'])

        def sample(phase):
            q = standard + phase * (wide - standard)
            return np.r_[q[:7], .4, q[7:], .7]

        start = sample(.45)
        actions = np.asarray([sample(phase) for phase in np.linspace(.22, .28, 32)])
        before = transforms(self.model, actions[:, SLOTS])
        self.assertLess(float(np.max(dict(elbow_lows(self.model, before))['left_elbow'])), .51)
        self.assertGreater(min(float(np.min(z)) for _, z in gripper_lows(self.model, before)), .51)

        action = dict(kind='task_policy', state=start.tolist(), actions=actions.tolist(),
                      operator_direct=True, operator_token='00000000-0000-0000-0000-000000000001',
                      run_id='00000000-0000-0000-0000-000000000002',
                      observation_id='00000000-0000-0000-0000-000000000003',
                      table_mode='model_led', task_execution_policy='bounded_prefix_v1',
                      joint_target_policy='range_margin_10pct_v1', continuity_version=1,
                      observation_budget=dict(version=1, age_seconds=0., force_prefix=False),
                      latency_budget=1., **binding(.50))
        result = plan(dict(start=start[SLOTS].tolist(), action=action), True)
        self.assertEqual(32, result['surface_repair']['accepted_steps'])
        repaired = verify_repair(self.model, actions, result, .50)
        np.testing.assert_array_equal(repaired[:, 7:], actions[:, 7:])
        self.assertGreater(np.max(np.abs(np.array(result['path']) - start[SLOTS])), .001)
        check_path(self.model, result['path'], .50)

        tampered = copy.deepcopy(result)
        tampered['surface_repair']['rows'][0][8] += .0001
        with self.assertRaises(ValueError):
            verify_repair(self.model, actions, tampered, .50)

    def height_task(self, start, actions, continuous):
        action = dict(kind='task_policy', state=start.tolist(), actions=actions.tolist(),
                      operator_direct=True, operator_token='00000000-0000-0000-0000-000000000001',
                      run_id='00000000-0000-0000-0000-000000000002',
                      observation_id='00000000-0000-0000-0000-000000000003',
                      table_mode='model_led', task_execution_policy='bounded_prefix_v1',
                      joint_target_policy='range_margin_10pct_v1',
                      observation_budget=dict(version=1, age_seconds=0., force_prefix=False),
                      latency_budget=1., **binding(.50))
        if continuous:
            action['continuity_version'] = 1
        return dict(start=start[SLOTS].tolist(), action=action)

    def test_excessively_low_first_gripper_can_make_a_safe_partial_approach(self):
        from app_planner_fixture import plan
        from preparation_geometry import default_pose_target
        from tip_height import gripper_lows

        # Keep this deliberately low prediction independent of preset calibration changes.
        history=json.loads((ROOT/'tests/Axol.Motion.Tests/table-ready-asymmetric-starts.json').read_text(encoding='utf-8'))
        wide=np.asarray(history[self.model.id]['splayed'])
        start = np.r_[wide[:7], .4, wide[7:], .7]
        actions = np.broadcast_to(start, (32, 16)).copy()
        actions[:, 0] -= .35
        actions[:, [7, 15]] = [.1, .9]
        self.assertLess(min(value for _, value in gripper_lows(self.model, self.model.transforms(actions[0, SLOTS]))), .480)

        for continuous in (False, True):
            with self.subTest(continuous=continuous):
                result = plan(self.height_task(start, actions, continuous), True)
                repair = result['surface_repair']
                self.assertEqual(1, repair['accepted_steps'])
                self.assertGreater(repair['approach_scale'], 0.)
                self.assertLess(repair['approach_scale'], 1.)
                path = np.asarray(result['path16'])
                np.testing.assert_allclose(path[:, [7, 15]], np.broadcast_to(start[[7, 15]], (len(path), 2)), atol=1e-10)
                self.assertGreater(np.max(np.abs(path[-1, SLOTS] - start[SLOTS])), .008)
                check_path(self.model, result['path'], .50)
                with self.assertRaisesRegex(ValueError, 'stationary task'):
                    verify_repair(self.model, actions, result, .50)
                changed = copy.deepcopy(result)
                changed['surface_repair']['rows'][0][7] = .1
                with self.assertRaisesRegex(ValueError, 'jaws held'):
                    verify_repair(self.model, actions, changed, .50, start)

    def test_lift_and_elbow_splay_can_repair_the_same_predicted_arm(self):
        from app_planner_fixture import plan
        from preparation_geometry import default_pose_target
        from tip_height import elbow_lows, gripper_lows

        # Preserve the captured asymmetric low-elbow case independently of preset edits.
        fixture=json.loads((Path(__file__).resolve().parents[2]/'tests/Axol.Motion.Tests/table-ready-asymmetric-starts.json').read_text(encoding='utf-8'))[self.model.id]
        standard=np.asarray(fixture['table']);wide=np.asarray(fixture['splayed'])
        q = standard + .22 * (wide - standard)
        q[4] -= .4
        first = np.r_[q[:7], .4, q[7:], .7]
        frames = self.model.transforms(q)
        self.assertLess(dict(elbow_lows(self.model, frames))['left_elbow'], .51)
        self.assertLess(min(value for name, value in gripper_lows(self.model, frames) if name.startswith('left_')), .51)
        actions = np.broadcast_to(first, (32, 16)).copy()
        start = np.r_[wide[:7], .4, wide[7:], .7]
        result = plan(self.height_task(start, actions, True), True)
        self.assertEqual(32, result['surface_repair']['accepted_steps'])
        self.assertIsNone(result['surface_repair'].get('approach_scale'))
        repaired = verify_repair(self.model, actions, result, .50)
        self.assertGreaterEqual(dict(elbow_lows(self.model, self.model.transforms(repaired[0, SLOTS])))['left_elbow'], .512 - 1e-9)
        check_path(self.model, result['path'], .50)

    def test_guarded_continuous_handoff_keeps_c2_and_validated_stopping_path(self):
        from app_planner_fixture import plan
        from task_trajectory import sample, braking_samples
        start = RETAINED[0].copy()
        start[[7, 15]] = np.clip(start[[7, 15]], 0, 1)
        actions = np.repeat(start[None, :], 32, axis=0)
        actions[:, 6] += np.arange(1, 33) * .0005
        action = dict(kind='task_policy', state=start.tolist(), actions=actions.tolist(),
                      operator_direct=True, operator_token='00000000-0000-0000-0000-000000000001',
                      run_id='00000000-0000-0000-0000-000000000002',
                      observation_id='00000000-0000-0000-0000-000000000003',
                      table_mode='model_led', task_execution_policy='bounded_prefix_v1',
                      joint_target_policy='range_margin_10pct_v1', continuity_version=1,
                      observation_budget=dict(version=1, age_seconds=0., force_prefix=False),
                      latency_budget=1., **binding(.451))
        request = dict(start=start[SLOTS].tolist(), action=action)
        parent = plan(request, True)
        q, v, a = sample(parent, .5)
        action['splice'] = dict(q=q.tolist(), v=v.tolist(), a=a.tolist(), start_at=12.,
                                parent_plan_id='00000000-0000-0000-0000-000000000004', elapsed=1., handoff_delay=1.)
        joined = plan(request, True)
        for key, expected in zip(('path16', 'velocity16', 'acceleration16'), (q, v, a)):
            np.testing.assert_allclose(joined[key][0], expected, atol=1e-10, rtol=0.)
        stopped, _, _ = braking_samples(joined, .5)
        check_path(self.model, stopped[:, SLOTS], .451)
        require_binding(joined, action)
        with self.assertRaises(ValueError):
            require_binding(joined, binding(.452))

    def test_repair_samples_never_repeat_in_status_or_preview_telemetry(self):
        from arm_server import ArmController, SimulatedArms
        from arm_interlock import Interlock
        from dataclasses import replace
        controller = ArmController(SimulatedArms(), Interlock())
        value = dict(id='fixture', path=[[0.] * 14] * 2, path16=[[0.] * 16] * 2,
                     velocity16=[[0.] * 16] * 2, acceleration16=[[0.] * 16] * 2,
                     surface_repair=dict(rows=RETAINED.tolist()), **binding(.451))
        controller.state = replace(controller.state, plan=value)
        self.assertNotIn('surface_repair', controller.status()['plan'])
        self.assertNotIn('surface_repair', controller.tasks.public_plan(value))
        self.assertEqual(.451, controller.status()['plan']['minimum_tip_height'])

    def test_fsharp_and_adapter_bind_floor_without_changing_exact_manual_target(self):
        from app_planner_fixture import plan
        from app_motion_bridge import accept_plan, digest
        request = dict(start=Q.tolist(), action=dict(kind='hold', **binding(.43)))
        result = plan(request, True)
        self.assertEqual(.43, result['minimum_tip_height'])
        self.assertEqual(VERSION, result['tip_height_version'])
        np.testing.assert_array_equal(Q, result['target'])
        request['action'].update(binding(.451))
        with self.assertRaisesRegex(ValueError, 'Scene height clearance'):
            plan(request, True)
        request['action'].update(binding(.43))
        text = json.dumps(request, separators=(',', ':'))
        tampered = copy.deepcopy(result)
        tampered.pop('minimum_tip_height')
        tampered['digest'] = digest(text, result['collision_profile'], tampered)
        with self.assertRaisesRegex(ValueError, 'constraint changed'):
            accept_plan(self.model, None, request, text, result['collision_profile'], tampered, {})


if __name__ == '__main__':
    unittest.main()
