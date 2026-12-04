"""Independent SDK surface clearance and task correction acceptance. No motor authority."""
from functools import lru_cache
import math
import os
from itertools import product
import numpy as np
from preparation_geometry import asset

VERSION = 3
MARGIN = .010
RETARGET_POLICY = "cartesian_table_retarget_v6"
GEOMETRY_ID = 'b671d9f0ffdd49342019ab4b5882f5cf2cf6cbd7c923db82cfec72bd7ca72e01'


def height_floor(message):
    height = message.get('minimum_tip_height')
    if height is None:
        return None
    if (type(height) not in (int, float) or not math.isfinite(height) or not -1. < height < 2.
            or type(message.get('tip_height_version')) is not int or message['tip_height_version'] != VERSION
            or message.get('gripper_surface_margin') != MARGIN or message.get('gripper_surface_geometry') != GEOMETRY_ID):
        raise ValueError('Matching scene height clearance support, 10 mm margin and geometry identity required')
    return float(height)


def bind_height(action, source):
    height = height_floor(source)
    if height is not None:
        action.update(minimum_tip_height=height, tip_height_version=VERSION,
                      gripper_surface_margin=MARGIN, gripper_surface_geometry=GEOMETRY_ID)
        if action.get("kind") == "task_policy" and action.get("operator_direct") is True:
            action["surface_retarget_policy"] = RETARGET_POLICY
    return action


@lru_cache(maxsize=4)
def references(model_id):
    data = asset('preparation_geometry.json', model_id)
    geometry = data.get('gripper_surfaces', {})
    if data['model_id'] != model_id or geometry.get('geometry_id') != GEOMETRY_ID:
        raise ValueError('Gripper surface geometry/model identity mismatch')
    result = []
    expected = {f'{side}_{part}' for side in ('left', 'right') for part in ('gripper', 'finger_1', 'finger_2')}
    for part in geometry.get('surfaces', []):
        points = np.asarray(part['vertices'], dtype=float)
        if part['name'] not in expected or part['link'] != part['name'].split('_')[0] + '_gripper' or points.ndim != 2 or points.shape[1] != 3 or not 4 <= len(points) <= 512 or not np.isfinite(points).all() or np.linalg.norm(points,axis=1).max() > .5:
            raise ValueError('Invalid gripper surface hull')
        result.append((part['name'], part['link'], points))
    if len(result) != 6 or {part[0] for part in result} != expected:
        raise ValueError('Six SDK gripper surfaces required')
    return tuple(result)


@lru_cache(maxsize=4)
def elbow_references(model_id):
    data = asset('preparation_geometry.json', model_id)
    if data['model_id'] != model_id:
        raise ValueError('Elbow envelope/model identity mismatch')
    parts = []
    for side in ('left', 'right'):
        link = side + '_e2'
        box = data['links'].get(link, {})
        bounds = np.asarray([box.get('min'), box.get('max')], dtype=float)
        if bounds.shape != (2, 3) or not np.isfinite(bounds).all() or np.any(bounds[0] >= bounds[1]):
            raise ValueError(f'Missing modeled {side} elbow envelope')
        corners = np.asarray(list(product(*bounds.T)))
        if np.linalg.norm(corners, axis=1).max() > .5:
            raise ValueError(f'Modeled {side} elbow exceeds the validated radius')
        parts.append((side + '_elbow', link, corners))
    return tuple(parts)


def _lows(frames, parts):
    return [(name, np.min(frame[..., 2, :3] @ points.T + frame[..., 2, 3, None], axis=-1))
            for name, link, points in parts for frame in (frames[link],)]


def gripper_lows(model, frames):
    return _lows(frames, references(model.id))


def elbow_lows(model, frames):
    return _lows(frames, elbow_references(model.id))


def lows(model, frames):
    return gripper_lows(model, frames) + elbow_lows(model, frames)


@lru_cache(maxsize=4)
def _arm_surface_references(model_id):
    data = asset('preparation_geometry.json', model_id)
    segments = []
    for side in ('left', 'right'):
        for suffix in ('s2', 's3', 'e1', 'w0', 'w1', 'w2'):
            link = f'{side}_{suffix}'
            bounds = data['links'][link]
            segments.append((link, link, np.asarray(list(product(*zip(bounds['min'], bounds['max']))))))
    return (*references(model_id), *elbow_references(model_id), *segments)


def arm_surface_lows(model, frames):
    return _lows(frames, _arm_surface_references(model.id))


def task_surface_lows(model, frames):
    if "AXOL_JETSON_PREVIEW" in os.environ:
        return arm_surface_lows(model, frames)
    return lows(model, frames)


def lowest_arm_parts(model, measured):
    """Display-only minima in the robot frame, using full-jaw and link envelopes."""
    heights = arm_surface_lows(model, model.transforms(np.asarray(measured)))
    result = {}
    for side in ('left', 'right'):
        part, height = min(((part, float(height)) for part, height in heights
                            if part.startswith(side + '_')), key=lambda item: item[1])
        if not math.isfinite(height):
            raise ValueError('Invalid arm height')
        result[side] = dict(part=part, height_m=height)
    return result


def _check_heights(heights, minimum, offset=0):
    floor = minimum + MARGIN
    name, low = min(((name, float(np.min(values))) for name, values in heights), key=lambda item: item[1])
    if low < floor - 1e-9:
        index=offset+next(int(np.argmin(values)) for part,values in heights if part==name)
        raise ValueError(f'Scene height clearance: {name} reaches {low:.4f} m; requires {floor:.4f} m including 10 mm clearance (sample {index}). Hold retained; supervised recovery required if already below the floor')


def check_frames(model, frames, minimum):
    if minimum is not None:
        _check_heights(lows(model, frames), minimum)


def check_elbows(model, frames, minimum):
    if minimum is not None:
        _check_heights(elbow_lows(model, frames), minimum)


def check_rows(model, rows, minimum, *, surfaces=lows):
    if minimum is None:
        return
    from preparation_kinematics import transforms
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 14 or not len(rows) or not np.isfinite(rows).all():
        raise ValueError('Invalid joint rows for gripper surface check')
    for index in range(0, len(rows), 512):
        _check_heights(surfaces(model, transforms(model, rows[index:index + 512])), minimum, index)


def _check_path(model, rows, minimum, part_lows):
    if minimum is None:
        return
    from preparation_kinematics import transforms
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 14 or not len(rows) or not np.isfinite(rows).all():
        raise ValueError('Invalid joint rows for scene height check')
    heights = part_lows(model, transforms(model, rows))
    _check_heights(heights, minimum)
    # Sum of URDF translation lengths plus the verified hull radius bounds
    # every vertex displacement under every upstream joint rotation.
    radius = .5 + sum(np.linalg.norm(origin[:3, 3]) for _, _, origin, _, _ in model.joints)
    floor = minimum + MARGIN
    values = np.min(np.stack([height for _, height in heights]), axis=0)

    def interval(a, ha, b, hb, depth, edge):
        displacement = radius * np.abs(a - b).sum() * .5
        if min(ha, hb) - displacement >= floor:
            return
        if depth >= 16:
            raise ValueError(f'Cannot certify scene height clearance between samples {edge} and {edge+1}')
        middle = (a + b) * .5
        frames = transforms(model, middle[None, :])
        middle_heights = part_lows(model, frames)
        _check_heights(middle_heights, minimum, edge)
        hm = min(float(value[0]) for _, value in middle_heights)
        interval(a, ha, middle, hm, depth + 1, edge)
        interval(middle, hm, b, hb, depth + 1, edge)

    for edge, (a, ha, b, hb) in enumerate(zip(rows[:-1], values[:-1], rows[1:], values[1:])):
        interval(a, ha, b, hb, 0, edge)



def check_path(model, rows, minimum):
    _check_path(model, rows, minimum, lows)


def check_arm_surface_path(model, rows, minimum):
    _check_path(model, rows, minimum, arm_surface_lows)


def check_elbow_path(model, rows, minimum):
    _check_path(model, rows, minimum, elbow_lows)


def require_binding(plan, source):
    if height_floor(plan) != height_floor(source):
        raise ValueError('Gripper surface constraint changed or is missing; plan again')


def verify_repair(model, predictions, plan, minimum, approach_start=None, action=None):
    """Accept only bounded wrist lifts and outward elbow repairs before retiming."""
    metadata = plan.get('surface_repair')
    if minimum is None:
        if metadata is not None:
            raise ValueError('Unexpected surface repair')
        return predictions
    if not isinstance(metadata, dict) or metadata.get('version') != VERSION:
        raise ValueError('Surface repair binding required')
    if metadata.get("policy") is not None or (action or {}).get("surface_retarget_policy") is not None:
        from task_surface_retarget import verify
        return verify(model,predictions,plan,minimum,action)
    rows = np.asarray(metadata.get('rows'), dtype=float)
    count = metadata.get('accepted_steps')
    if rows.shape != (32, 16) or not np.isfinite(rows).all() or type(count) is not int or not 1 <= count <= 32:
        raise ValueError('Invalid repaired prediction prefix')
    slots = [0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14]
    fraction = metadata.get('approach_scale')
    if fraction is not None:
        if approach_start is None or type(fraction) not in (int, float) or fraction not in (.75, .5, .375, .25, .125, .0625) or count != 1:
            raise ValueError('Surface approach requires an explicit stationary task and a bounded fraction')
        start = np.asarray(approach_start, dtype=float)
        first = predictions[0, slots]
        target = start[slots] + fraction * (first - start[slots])
        raw_low = min(value for _, value in gripper_lows(model, model.transforms(first)))
        if (raw_low >= minimum + MARGIN - .0299
                or np.any(first < model.limits[:, 0]) or np.any(first > model.limits[:, 1])
                or np.max(np.abs(target - start[slots])) < math.radians(.5)
                or not np.array_equal(rows[:, [7, 15]], np.broadcast_to(start[[7, 15]], (32, 2)))
                or not np.allclose(rows[:, slots], target, atol=1e-10, rtol=0.)):
            raise ValueError('Surface approach must stop short of the first low target with the jaws held')
        check_path(model, [start[slots], target], minimum)
        check_rows(model, [target], minimum + .002)
        return rows

    preserved_jaws = np.array_equal(rows[:count, [7, 15]], predictions[:count, [7, 15]])
    padded_tail = count == 32 or np.array_equal(rows[count:], np.broadcast_to(rows[count - 1], (32 - count, 16)))
    if not preserved_jaws or not padded_tail:
        raise ValueError('Surface repair changed gripper ordering or discarded prefix')
    if np.any(rows[:, slots] < model.limits[:, 0]) or np.any(rows[:, slots] > model.limits[:, 1]):
        raise ValueError('Surface repair exceeds joint limits')
    from preparation_kinematics import transforms
    before = transforms(model, predictions[:count, slots])
    after = transforms(model, rows[:count, slots])
    original_heights = gripper_lows(model, before)
    original_elbows = dict(elbow_lows(model, before))
    repaired_elbows = dict(elbow_lows(model, after))
    floor = minimum + MARGIN
    for side, offset, sign in (('left', 0, 1), ('right', 8, -1)):
        a, b = before[side + '_gripper'], after[side + '_gripper']
        delta = b[:, :3, 3] - a[:, :3, 3]
        cosine = (np.einsum('nij,nij->n', a[:, :3, :3], b[:, :3, :3]) - 1) * .5
        angle = np.arccos(np.clip(cosine, -1, 1))
        if (np.linalg.norm(delta[:, :2], axis=1).max() > .001 + 1e-9
                or delta[:, 2].min() < -1e-9 or delta[:, 2].max() > .030 + 1e-9
                or angle.max() > math.radians(1) + 1e-9):
            raise ValueError('Surface repair exceeds vertical, horizontal or orientation bounds')
        gripper_clear = np.min(np.stack([height for name, height in original_heights if name.startswith(side + '_')]), axis=0) >= floor
        elbow_before = original_elbows[side + '_elbow']
        changes = np.abs(rows[:count, offset:offset + 7] - predictions[:count, offset:offset + 7])
        changed = np.any(changes > 0, axis=1)
        splayed = changed & gripper_clear & (elbow_before < floor)
        if np.any(changed & gripper_clear & ~splayed):
            raise ValueError('Surface repair changed an already-clear arm')
        if np.any(splayed):
            outward = sign * (after[side + '_e2'][:, 1, 3] - before[side + '_e2'][:, 1, 3])
            if (np.any(elbow_before[splayed] < floor - .015 - 1e-9)
                    or np.any(repaired_elbows[side + '_elbow'][splayed] < floor + .002 - 1e-9)
                    or np.any(outward[splayed] <= .00001 - 1e-9)
                    or np.any(outward[splayed] > .06 + 1e-9)
                    or np.any(changes[splayed] > .18 + 1e-9)
                    or np.any(np.linalg.norm(delta[splayed], axis=1) > .001 + 1e-9)):
                raise ValueError('Surface repair exceeds outward elbow bounds')
    check_rows(model, rows[:, slots], minimum)
    return rows
