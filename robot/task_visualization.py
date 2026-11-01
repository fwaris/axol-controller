"""Display-only policy geometry. No executable trajectory or motor imports."""
import math
import numpy as np
from policy_trial import ARM_SLOTS, LINKS


def display_row(value):
    # Geometry is not a target. Keep numeric/resource bounds, but do not clamp
    # or certify the model's joint/gripper values against actuator limits.
    if (not isinstance(value, list) or len(value) != 16
        or any(type(x) not in (int, float) or not math.isfinite(x) or abs(x) > 100 for x in value)):
        raise ValueError("Display waypoints require sixteen finite, bounded channels")
    return np.asarray(value, dtype=float)


def make_visualization(model, request, simulate=False):
    action = request["action"]
    start = display_row(action["state"])
    raw = action["actions"]
    if not isinstance(raw, list) or len(raw) != 32:
        raise ValueError("Expected 32 visualization waypoints")
    rows = [start] + [display_row(row) for row in raw]
    links = []
    for row in rows:
        q = row[ARM_SLOTS]
        frames = model.transforms(q)
        tips = model.tips(q)
        points = ([frames[name][:3, 3].tolist() for name in LINKS[:8]] + [tips[0].tolist()]
                  + [frames[name][:3, 3].tolist() for name in LINKS[8:]] + [tips[1].tolist()])
        if any(not math.isfinite(x) or abs(x) > 3 for point in points for x in point):
            raise ValueError("Invalid visualization geometry")
        links.append(points)
    # Four seconds is illustrative playback timing, never a control trajectory.
    # Deliberately omit paths, plan IDs, digests, and all execution metadata.
    return dict(visualization_only=True, model_id=model.id, duration=4., links=links)
