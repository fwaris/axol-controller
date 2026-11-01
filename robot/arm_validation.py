"""Independent trajectory acceptance checks; never creates or retimes a route."""
import math
import numpy as np
from arm_model import RATE,MAX_FRAMES,MAX_VEL,MAX_ACCEL,MAX_TIP_SPEED,vector

def validate_translation_path(raw, model, start, action, extra_checks=True):
    if not isinstance(raw, list) or not 2 <= len(raw) <= MAX_FRAMES:
        raise ValueError("MathNet trajectory size invalid")
    path = np.asarray([vector(q, 14) for q in raw])
    if not np.array_equal(path[0], start):
        raise ValueError("MathNet trajectory does not begin at the planning start")
    if np.any(path < model.limits[:, 0]) or np.any(path > model.limits[:, 1]):
        raise ValueError("MathNet trajectory exceeds joint limits")
    if action.get("kind") != "translate" or action.get("side") not in ("left", "right"):
        raise ValueError("MathNet supports hand translations only")
    side = 0 if action["side"] == "left" else 1
    other = slice((1-side)*7, (2-side)*7)
    if not np.all(path[:, other] == start[other]):
        raise ValueError("MathNet moved the unrequested arm")
    velocity = np.diff(path, axis=0) * RATE
    accel = np.diff(np.vstack((np.zeros((1, 14)), velocity, np.zeros((1, 14)))), axis=0) * RATE
    tips = np.asarray([model.tips(q) for q in path])
    tip_speed = np.linalg.norm(np.diff(tips, axis=0), axis=2).max(initial=0) * RATE
    if (np.abs(velocity).max(initial=0) > MAX_VEL * 1.00001
            or np.abs(accel).max(initial=0) > MAX_ACCEL * 1.00001
            or tip_speed > MAX_TIP_SPEED * 1.00001):
        raise ValueError("MathNet trajectory exceeds speed/acceleration limits")
    # Much tighter commissioning checks than the SDK planner's general tolerance.
    initial_rotation = model.transforms(start)[f"{action['side']}_gripper"][:3, :3]
    delta = vector(action.get("delta"), 3)
    if not 0 < np.linalg.norm(delta) <= .100001:
        raise ValueError("Translation must be between zero and 10 cm")
    for q, tip in zip(path if extra_checks else (), tips[:, side] if extra_checks else ()):
        rotation_now = model.transforms(q)[f"{action['side']}_gripper"][:3, :3]
        angle = math.acos(np.clip((np.trace(rotation_now.T @ initial_rotation)-1)/2, -1, 1))
        along = np.clip(np.dot(tip-tips[0, side], delta) / np.dot(delta, delta), 0, 1)
        if angle > math.radians(.1) or np.linalg.norm(tip-(tips[0, side]+along*delta)) > .0001:
            raise ValueError("MathNet straight-line/orientation tolerance exceeded")
    if np.linalg.norm(tips[-1, side]-tips[0, side]-delta) > (.0001 if extra_checks else .005):
        raise ValueError("MathNet did not reach the requested gripper-tip translation")
    return path, tips

def validate_rest_clearance(distances, floor, initial, recovering, previous=None, final=False):
    """Only rest recovery may leave pre-existing model overlap; never worsen it."""
    if not np.all(np.isfinite(distances)):
        raise ValueError("Invalid SDK reset collision distances")
    if np.any(distances[:, ~recovering] < floor[~recovering]):
        raise ValueError("SDK reset creates a new clearance violation")
    selected = distances[:, recovering]
    # Small fluctuations may occur while leaving an existing capsule overlap.
    # No sample may worsen the starting clearance (1 micrometre numeric slack).
    if np.any(selected < initial[recovering] - 1e-6):
        raise ValueError("SDK reset worsens starting clearance; use guarded teleoperation recovery")
    if final and np.any(distances[-1] < floor):
        raise ValueError("SDK rest endpoint fails torso/arm clearance")
    return distances[-1].copy()
