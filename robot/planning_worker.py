"""Isolated bridge to app-side F# planning. No local planning fallback or motors."""
import json
import os
import sys
import time
from arm_model import RATE  # Establish numerical thread limits before bridge imports.
from planner_wire import encode_response
from app_motion_bridge import plan_on_app

def plan(request, simulate=False):
    return plan_on_app(request, simulate)

def main():
    # SDK/native diagnostics must never corrupt the response pipe.
    protocol = os.fdopen(os.dup(sys.stdout.fileno()), "wb")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    with protocol:
        while True:
            raw = sys.stdin.readline(1048577)
            if not raw: break
            request_id = None
            try:
                if len(raw) > 1048576 or not raw.endswith("\n"):
                    raise ValueError("Oversized or incomplete planner request")
                request = json.loads(raw)
                request_id = request.get("request_id")
                began = time.perf_counter()
                if request.get("warmup") is True:
                    from app_motion_model import model_bundle, collision_context
                    simulate = "--simulate" in sys.argv
                    model_bundle(simulate)
                    model_ready = time.perf_counter()
                    from sdk_collision import sdk_validate
                    import numpy as np
                    _, solver, _, _ = collision_context(simulate)
                    sdk_validate(solver, np.zeros((1, 14)))
                    response = dict(ok=True, request_id=request_id, timings=dict(
                        robot_model_seconds=model_ready-began,
                        robot_checker_warmup_seconds=time.perf_counter()-model_ready))
                else:
                    accepted = plan(request, "--simulate" in sys.argv)
                    timings = accepted.pop('_planner_timings', {})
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
