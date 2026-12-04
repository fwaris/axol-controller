"""Numerical parity for initial, preview, and successor solved chunks."""
import copy
import json
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from app_motion_bridge import solved_validator_revision
from arm_model import Model
from jetson_cartesian import solved_task
from task_trajectory import sample
from workstation_preflight import preflight


class WorkstationPreflightTests(unittest.TestCase):
    def setUp(self):
        capture = json.loads((ROOT / "tests/Axol.Client.Tests/solved-camera-replay.json").read_text())[0]
        self.model = Model(ROOT / "training/geometry/axol-runtime-sdk-0.2.37.urdf")
        self.request, self.chunk = capture["request"], capture["chunk"]
        action = self.request["action"]
        action["solved_validator_revision"] = solved_validator_revision()
        action.pop("execution_strategy")
        action.pop("reserve_entry_version")
        self.chunk["approach_fraction"] = None
        # Small observable motion with a safe terminal hold.
        row = action["state"].copy()
        row[6] += .006
        self.chunk["rows"] = [row]

    def message(self):
        return dict(request=self.request, chunk=self.chunk, preview=False)

    def compare(self):
        expected = solved_task(self.model, None, self.chunk["profile_id"], self.request, self.chunk)
        local = preflight(self.model, self.message())
        np.testing.assert_array_equal(local["path"], expected["path"])
        self.assertEqual(len(local["reserves"]), len(expected["path"]))
        return expected

    def test_single_chunk_and_streaming_successor(self):
        self.compare()
        action = self.request["action"]
        action["continuity_version"] = 1
        parent = self.compare()
        q,v,a = sample(parent, .1)
        splice = dict(q=q.tolist(), v=v.tolist(), a=a.tolist(), elapsed=.1, start_at=7.,
                      handoff_delay=.1, parent_plan_id="00000000-0000-0000-0000-000000000010")
        action["splice"] = splice
        self.chunk["parent_plan_id"] = splice["parent_plan_id"]
        self.compare()
        self.chunk["parent_plan_id"] = None
        with self.assertRaisesRegex(ValueError, "binding"):
            preflight(self.model, self.message())

    def test_partial_approach_holds_live_jaws_after_checking_observed_intent(self):
        action = self.request["action"]
        action.update(execution_strategy="observe_move_hold_v1", reserve_entry_version=1)
        self.chunk["approach_fraction"] = .125
        self.compare()
        measured = [action["state"][7] - .001, action["state"][15] - .002]
        self.request["measured_grippers"] = measured
        plan = self.compare()
        np.testing.assert_allclose(np.asarray(plan["path16"])[:, [7, 15]] - measured, 0., atol=1e-12)
        self.assertEqual([], plan["source_row_samples"])
        self.chunk["rows"][0][7] = measured[0]
        with self.assertRaisesRegex(ValueError, "observed jaw targets"):
            preflight(self.model, self.message())

    def test_progress_forecast_uses_history_and_operator_guards(self):
        from sequential_cycle import describe, forecast_progress, progress_guards
        state = self.request["action"]["state"]
        still = describe(self.model, state, state)
        recent = [dict(commanded=still, achieved=still)] * 2
        guards = progress_guards(None)
        action = dict(preflight_progress=dict(history=recent, guards=guards))
        plan = dict(native_start=state, native_target=state)
        with self.assertRaisesRegex(ValueError, "three negligible"):
            forecast_progress(self.model, action, plan)
        guards["negligible"] = False
        forecast_progress(self.model, action, plan)
        guards["negligible"] = True
        plan["native_target"] = state.copy()
        plan["native_target"][7] += .02
        forecast_progress(self.model, action, plan)

    def test_predicted_reversal_uses_measured_history(self):
        from sequential_cycle import describe, forecast_progress, progress_guards
        state = self.request["action"]["state"]
        def step(delta):
            target = state.copy()
            target[7] += delta
            return describe(self.model, state, target)
        history = [dict(commanded=step(delta), achieved=step(delta)) for delta in (.04, -.02)]
        guards = progress_guards(None)
        action = dict(preflight_progress=dict(history=history, guards=guards))
        target = state.copy()
        target[7] -= .02
        plan = dict(native_start=state, native_target=target)
        with self.assertRaisesRegex(ValueError, "Repeated reversing"):
            forecast_progress(self.model, action, plan)
        guards["reversing"] = False
        forecast_progress(self.model, action, plan)

    def test_stale_revision_joint_limit_floor_and_age_reject(self):
        message = self.message()
        def check(change, error, exception=ValueError):
            altered = copy.deepcopy(message)
            change(altered["request"]["action"], altered["chunk"], altered)
            with self.assertRaisesRegex(exception, error):
                preflight(self.model, altered)
        check(lambda a,c,m: a.pop("solved_validator_revision"), "revisions differ", RuntimeError)
        check(lambda a,c,m: c["rows"][0].__setitem__(0,50.), "limit|bounds")
        check(lambda a,c,m: a.update(minimum_tip_height=1.1), "clearance|Clearance")
        check(lambda a,c,m: m.update(elapsed=40.), "fresh|age|budget")
