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

    def test_selected_limits_match_in_workstation_and_final_plan(self):
        from task_completion import task_constraints, CYCLE_DEFAULTS
        from sequential_cycle import progress_guards
        action=self.request["action"]
        limits=dict(CYCLE_DEFAULTS, stable_ms=300, extra_body_mm=2, start_joint_mdeg=250)
        action["task_constraints"]=task_constraints(dict(action,id=action["run_id"],
            progress_guards=progress_guards(None),task_guard_limits=limits,endpoint_position_tolerance_mm=4),
            self.model.id,1.,2.,500,6.)
        self.compare()
        stale=self.message()
        stale["request"]["start"][0]+=float(np.radians(.35))
        with self.assertRaisesRegex(ValueError,"observe and predict again"):
            preflight(self.model,stale)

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

    def test_task_constraints_follow_jetson_overrides_and_reject_mismatch(self):
        from task_completion import task_constraints
        from sequential_cycle import progress_guards
        action = self.request["action"]
        guards = dict(progress_guards(None), negligible=False)
        policy = task_constraints(dict(action, id=action["run_id"], progress_guards=guards),
                                  self.model.id, .70, 1.7, 1350, 4.)
        action["task_constraints"] = policy
        self.compare()
        self.assertEqual(.70, policy["endpoint"]["joint_deg"])
        self.assertFalse(policy["progress"]["negligible"])
        for key, value in (("run_id", "stale"), ("model_id", "other"), ("floor_m", .01)):
            altered = copy.deepcopy(self.message())
            altered["request"]["action"]["task_constraints"][key] = value
            with self.assertRaisesRegex(ValueError, "constraints changed"):
                preflight(self.model, altered)
        stale = copy.deepcopy(self.message())
        stale["request"]["start"][0] += float(np.radians(.51))
        with self.assertRaisesRegex(ValueError, "observe and predict again"):
            preflight(self.model, stale)
        deadline = copy.deepcopy(self.message())
        deadline["request"]["action"]["task_remaining_s"] = .1
        with self.assertRaisesRegex(ValueError, "Task deadline"):
            preflight(self.model, deadline)
        policy["cycle"]["max_travel_m"] *= 2
        with self.assertRaisesRegex(ValueError, "Unsupported effective"):
            preflight(self.model, self.message())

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
