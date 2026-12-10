"""Workstation numerical preflight. Standard I/O only, no hardware or transport."""
import json
import math
import sys
import numpy as np
from arm_model import Model
from sequential_cycle import forecast_progress
from native_actions import TASK_OBSERVATION_TIMEOUT, TASK_OBSERVATION_RESERVE
from app_motion_bridge import accept_plan, solved_sweep_margins, solved_validator_revision
from jetson_cartesian import solved_preview_action, solved_preview_request, solved_task


def preflight(model, message):
    chunk = message["chunk"]
    request = message["request"]
    contract = request if message["preview"] else request["action"]
    if contract.get("solved_validator_revision") != solved_validator_revision():
        raise RuntimeError("Workstation and Jetson validation revisions differ. Update the Jetson adapter and reconnect.")
    elapsed = message.get("elapsed", 0.)
    if not math.isfinite(elapsed) or elapsed < 0:
        raise ValueError("Invalid local planning time")
    if message["preview"]:
        action = solved_preview_action(request, request["state"], chunk["run_id"], chunk,
                                      request.get("age_seconds", 0.) + elapsed)
        request, chunk = solved_preview_request(action)
    else:
        budget = contract["observation_budget"]
        request = dict(request, action=dict(contract, observation_budget=dict(
            budget, age_seconds=budget["age_seconds"] + elapsed)))
    # The parent evaluates the authenticated exported SDK collision model
    # on every returned sample before a chunk can be delivered.
    plan = solved_task(model, None, chunk["profile_id"], request, chunk)
    forecast_progress(model, request["action"], plan)
    budget = request["action"]["observation_budget"]
    # Relative to receipt of the planning context on Windows. No clock offset
    # between machines is required for this upper bound on submission time.
    from task_completion import cycle_limits
    deadline = (elapsed + cycle_limits(request["action"].get("task_constraints"))["age_s"] - TASK_OBSERVATION_RESERVE -
                budget["age_seconds"] - plan["duration"] - budget.get("delivery_reserve_seconds", 0.))
    if "task_remaining_s" in request["action"]:
        deadline = min(deadline, request["action"]["task_remaining_s"] - plan["duration"]
                       - budget.get("delivery_reserve_seconds", 0.))
    if "splice" in request["action"]:
        deadline = min(deadline, request["action"]["splice"]["handoff_delay"])
    if message.get("native_sweep_version") == 1:
        radius = .5 + sum(np.linalg.norm(origin[:3, 3]) for _, _, origin, _, _ in model.joints)
        extra = cycle_limits(request["action"].get("task_constraints"))["extra_body_mm"]/1000.
        return dict(path=plan["path"], sweep_radius=radius, extra_clearance=extra,
                    latest_submission_elapsed=deadline)
    path = np.asarray(plan["path"])
    return dict(path=plan["path"], reserves=(solved_sweep_margins(model, path)+cycle_limits(request["action"].get("task_constraints"))["extra_body_mm"]/1000.).tolist(),
                latest_submission_elapsed=deadline)


def desktop_plan(model, message):
    raw = message["request_text"]
    request = json.loads(raw)
    revision = message["context"].get("validator_revision", request["action"].get("validator_revision"))
    if revision is not None and revision != solved_validator_revision():
        raise ValueError("Workstation and Jetson validation revisions differ. Update the Jetson adapter and reconnect.")
    plan = message["plan"]
    main = np.asarray(plan.get("path"))
    checks = []

    def collect(path, rest):
        entry = dict(rest=rest)
        if not np.array_equal(path, main):
            entry["rows"] = np.asarray(path).tolist()
        checks.append(entry)

    # The numerical host executes these SDK queries using the robot profile
    # (including measurement normalization and rest recovery spans).
    accept_plan(model, None, request, raw, message["profile_id"], plan,
                message["context"], sdk_checks=(lambda _, path: collect(path, False),
                                                lambda _, path: collect(path, True)))
    forecast_progress(model, request["action"], plan)
    return dict(checks=checks)


if __name__ == "__main__":
    if sys.argv[1:] == ["--revision"]:
        print(solved_validator_revision())
        sys.exit(0)
    message = json.load(sys.stdin)
    model = Model(message["urdf"])
    try:
        result = desktop_plan(model, message) if "request_text" in message else preflight(model, message)
    except ValueError as error:
        result = dict(rejected=str(error))
    json.dump(result, sys.stdout, separators=(",", ":"), allow_nan=False)
