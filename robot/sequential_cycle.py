"""Observe/move/hold contract and progress evidence. No motor authority."""
import math
import numpy as np

STRATEGY = 'observe_move_hold_v1'
MAX_SECONDS = 4.
MAX_TRAVEL = .010


def strategy(value):
    selected = value.get('execution_strategy')
    if selected is None:
        return False
    if selected != STRATEGY or value.get('continuity_version') is not None or value.get('splice') is not None:
        raise ValueError('Incompatible observe/move/hold strategy')
    return True


def ordered_rows(source, predictions):
    """Reach each arm target before its jaw command; never skip a jaw edge."""
    rows = []
    previous = np.asarray(source, dtype=float)
    for target in predictions:
        target = np.asarray(target, dtype=float)
        approach = target.copy()
        approach[[7, 15]] = previous[[7, 15]]
        rows.extend((approach, target.copy()))
        previous = target
    return np.asarray(rows)


def validate_bounds(model, plan):
    if not 0 < plan['duration'] <= MAX_SECONDS + 1e-9:
        raise ValueError('Sequential move exceeds four seconds including stop')
    path = np.asarray(plan['path16'])
    points = np.asarray([model.tips(np.r_[row[:7], row[8:15]]) for row in path])
    travel = np.linalg.norm(np.diff(points, axis=0), axis=2).sum(axis=0)
    if np.any(travel > MAX_TRAVEL + 1e-9):
        raise ValueError('Sequential move exceeds ten millimetres of hand travel')
    if any(np.abs(np.asarray(plan[key])[-1]).max() > 1e-10 for key in ('velocity16', 'acceleration16')):
        raise ValueError('Sequential move lacks a complete validated stop')
    return travel.tolist()


def describe(model, before, after):
    """Signed tool displacement, rotation vector and jaws, with readable units."""
    before, after = np.asarray(before), np.asarray(after)
    a = model.transforms(np.r_[before[:7], before[8:15]])
    b = model.transforms(np.r_[after[:7], after[8:15]])
    features, travel, rotation = [], [], []
    for side, jaw in (('left', 7), ('right', 15)):
        first, last = a[side + '_gripper'], b[side + '_gripper']
        delta = (last[:3, 3] - first[:3, 3]) * 1000
        matrix = last[:3, :3] @ first[:3, :3].T
        theta = math.acos(np.clip((np.trace(matrix) - 1) / 2, -1, 1))
        vector = np.array([matrix[2, 1]-matrix[1, 2], matrix[0, 2]-matrix[2, 0], matrix[1, 0]-matrix[0, 1]])
        vector *= .5 if theta < 1e-8 else theta / (2 * math.sin(theta))
        degrees = np.degrees(vector)
        features.extend([*delta, *(degrees / .5), (after[jaw]-before[jaw]) / .01])
        travel.append(float(np.linalg.norm(delta)))
        rotation.append(math.degrees(theta))
    return dict(features=features, displacement_mm=travel, rotation_deg=rotation,
                jaw_change=(after[[7, 15]]-before[[7, 15]]).tolist(),
                maximum_joint_change_deg=float(np.degrees(np.abs(after[np.r_[0:7, 8:15]]-before[np.r_[0:7, 8:15]])).max()))


def progress_outcome(history):
    """Evidence of response only, never proof of task completion."""
    recent = history[-3:]
    if len(recent) < 3:
        return None
    command = [np.asarray(item['commanded']['features']) for item in recent]
    actual = [np.asarray(item['achieved']['features']) for item in recent]
    if all(np.linalg.norm(c) >= 1. and np.linalg.norm(a) < .2 * np.linalg.norm(c)
           for c, a in zip(command, actual)):
        return 'Robot did not follow the target'
    if all(np.linalg.norm(c) < 1. for c in command) and all(np.linalg.norm(a) < 1. for a in actual):
        return 'No feasible movement: three negligible predictions'
    lengths = sum(np.linalg.norm(a) for a in actual)
    if (lengths >= 3. and np.linalg.norm(sum(actual)) < .25 * lengths
            and any(np.dot(a, b) < 0 for a, b in zip(actual, actual[1:]))):
        return 'Repeated reversing predictions'
    return None
