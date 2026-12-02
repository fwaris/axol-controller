"""Run inside the Jetson SDK interpreter, using only the numerical validation API."""

import gzip
import json
from pathlib import Path
import sys
from time import perf_counter

sys.path.insert(0, str(Path.home() / ".local/share/axol-controller"))
from app_motion_model import collision_context, model_bundle
from app_motion_bridge import accept_plan
import sdk_collision
from sdk_collision import sdk_validate
import numpy as np

root = Path(__file__).parent
start = perf_counter()
model, solver, _, _ = collision_context(False)
assert solver is not None
profile = model_bundle(False)["profile_id"]
sdk_validate(solver, np.zeros((1, 14)))
print(json.dumps(dict(profile=profile, warmup_s=perf_counter() - start)), flush=True)
for path in sorted(root.glob("*.json.gz")):
    packet = json.loads(gzip.decompress(path.read_bytes()))
    plan = packet["plan"]
    request = packet["request"]
    begin = perf_counter()
    try:
        accept_plan(
            model,
            solver,
            json.loads(request),
            request,
            profile,
            plan,
            {"default_contact_threshold": 6.0},
        )
        seconds = [perf_counter() - begin]
        for _ in range(2):
            begin = perf_counter()
            accept_plan(
                model,
                solver,
                json.loads(request),
                request,
                profile,
                plan,
                {"default_contact_threshold": 6.0},
            )
            seconds.append(perf_counter() - begin)
        floors, check = sdk_collision._sdk_checker
        minimum, margin = float("inf"), float("inf")
        for offset in range(0, len(plan["path"]), 128):
            rows = np.array(
                [
                    solver.to_pyroki_order(np.array(q))
                    for q in plan["path"][offset : offset + 128]
                ]
            )
            padded = np.pad(rows, ((0, 128 - len(rows)), (0, 0)), mode="edge")
            distances = np.asarray(check(padded))[: len(rows)]
            minimum = min(minimum, float(distances.min()))
            margin = min(margin, float((distances - (floors - 0.001)).min()))
        result = dict(
            accepted=True,
            seconds=float(np.median(seconds)),
            trials_s=seconds,
            min_sdk_distance_m=minimum,
            min_sdk_margin_m=margin,
        )
    except Exception as exc:
        result = dict(accepted=False, error=str(exc))
    print(json.dumps(dict(packet=path.name, **result)), flush=True)
