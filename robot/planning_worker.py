"""Isolated bridge to app-side F# planning. No local planning fallback or motors."""
import json
import os
import sys
from arm_model import RATE  # Establish numerical thread limits before bridge imports.
from app_motion_bridge import plan_on_app

def plan(request, simulate=False):
    return plan_on_app(request, simulate)

def main():
    # SDK/native diagnostics must never corrupt the response pipe.
    protocol = os.fdopen(os.dup(sys.stdout.fileno()), "w")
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
                response = {"ok": True, "request_id": request_id,
                            "plan": plan(request, "--simulate" in sys.argv)}
            except Exception as error:
                response = {"ok": False, "request_id": request_id, "error": str(error)}
            print(json.dumps(response, allow_nan=False), file=protocol, flush=True)
            if "--server" not in sys.argv: break

if __name__ == "__main__": main()
