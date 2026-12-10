"""Isolated bridge to app-side F# planning. No local planning fallback or motors."""
import json
import os
import sys
import time
from arm_model import RATE  # Establish numerical thread limits before bridge imports.
from planner_wire import encode_response
from app_motion_bridge import plan_on_app, accept_desktop_task, MAX_TASK_UPLOAD

def plan(request, simulate=False):
    action=request["action"]
    if action.get("kind")=="task_visualization" and action.get("solved_joint_version")==1:
        from jetson_cartesian import solved_preview
        return solved_preview(action,simulate)
    if "AXOL_JETSON_PREVIEW" in os.environ:
        if action.get("kind") == "task_policy":
            raise ValueError("Jetson tasks require a workstation-cleared joint upload")
        from jetson_pose import named_pose
        limits = json.loads(os.environ["AXOL_JETSON_PREVIEW"])
        if "elbow_speed" in request:
            limits["elbow"] = request["elbow_speed"]
        return named_pose(request, simulate, limits)
    return plan_on_app(request, simulate)

def main():
    # SDK/native diagnostics must never corrupt the response pipe.
    protocol = os.fdopen(os.dup(sys.stdout.fileno()), "wb")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    source = sys.stdin.buffer
    with protocol:
        while True:
            raw = source.readline(1048577)
            if not raw: break
            request_id = None
            try:
                if len(raw) > 1048576 or not raw.endswith(b"\n"):
                    raise ValueError("Oversized or incomplete planner request")
                request = json.loads(raw)
                request_id = request.get("request_id")
                began = time.perf_counter()
                simulate = "--simulate" in sys.argv
                if request.get("warmup") is True:
                    from app_motion_model import model_bundle, collision_context
                    profile = model_bundle(simulate)
                    model_ready = time.perf_counter()
                    from sdk_collision import sdk_validate
                    import numpy as np
                    _, solver, _, _ = collision_context(simulate)
                    sdk_validate(solver, np.zeros((1, 14)))
                    response = dict(ok=True, request_id=request_id, profile=profile, timings=dict(
                        robot_model_seconds=model_ready-began,
                        robot_checker_warmup_seconds=time.perf_counter()-model_ready))
                else:
                    size = request.get("desktop_bytes")
                    if size is None:
                        accepted = plan(request, simulate)
                    else:
                        if "AXOL_JETSON_PREVIEW" in os.environ:
                            action = json.loads(request["desktop_request"])["action"]
                            if (os.environ.get("AXOL_JETSON_NAMED_EXECUTION") != "1"
                                    or action.get("kind") != "task_policy" or action.get("solved_joint_version") != 1):
                                raise ValueError("Jetson uploads require an enabled workstation-cleared task")
                        if type(size) is not int or not 0 < size <= MAX_TASK_UPLOAD:
                            raise ValueError("Invalid desktop task upload length")
                        payload = source.read(size)
                        if len(payload) != size:
                            raise ValueError("Incomplete desktop task upload")
                        accepted = accept_desktop_task(request["desktop_request"], payload, simulate)
                    timings = accepted.pop('_planner_timings', {})
                    for timing_name, target in (("jetson_plan_seconds", "jetson_planning_ms"),
                                           ("robot_plan_seconds", "jetson_planning_ms"),
                                           ("robot_validation_seconds", "jetson_validation_ms")):
                        if timings.get(timing_name) is not None:
                            timings[target] = timings[timing_name] * 1000
                    response = dict(ok=True, request_id=request_id, plan=accepted, timings=timings)
                response["worker_seconds"] = time.perf_counter() - began
            except Exception as error:
                response = {"ok": False, "request_id": request_id, "error": str(error)}
            header, buffers = encode_response(response)
            protocol.write(header)
            for buffer in buffers:
                protocol.write(buffer)
            protocol.flush()
            if "--server" not in sys.argv: break

if __name__ == "__main__": main()
