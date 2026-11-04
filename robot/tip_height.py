"""Independent SDK surface clearance and task correction acceptance. No motor authority."""
from functools import lru_cache
import math
import numpy as np
from preparation_geometry import asset

VERSION = 2
MARGIN = .010
GEOMETRY_ID = 'b671d9f0ffdd49342019ab4b5882f5cf2cf6cbd7c923db82cfec72bd7ca72e01'


def height_floor(message):
    height = message.get('minimum_tip_height')
    if height is None:
        return None
    if (type(height) not in (int, float) or not math.isfinite(height) or not -1. < height < 2.
            or type(message.get('tip_height_version')) is not int or message['tip_height_version'] != VERSION
            or message.get('gripper_surface_margin') != MARGIN or message.get('gripper_surface_geometry') != GEOMETRY_ID):
        raise ValueError('Matching full gripper surface support, 10 mm margin and geometry identity required')
    return float(height)


def bind_height(action, source):
    height = height_floor(source)
    if height is not None:
        action.update(minimum_tip_height=height, tip_height_version=VERSION,
                      gripper_surface_margin=MARGIN, gripper_surface_geometry=GEOMETRY_ID)
    return action


@lru_cache(maxsize=4)
def references(model_id):
    data = asset('preparation_geometry.json')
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


def lows(model, frames):
    return [(name, np.min(frame[..., 2, :3] @ points.T + frame[..., 2, 3, None], axis=-1))
            for name, link, points in references(model.id) for frame in (frames[link],)]


def check_frames(model, frames, minimum):
    if minimum is None:
        return
    floor = minimum + MARGIN
    name, low = min(((name, float(np.min(heights))) for name, heights in lows(model, frames)), key=lambda item: item[1])
    if low < floor - 1e-9:
        raise ValueError(f'Gripper surface clearance: {name} reaches {low:.4f} m; requires {floor:.4f} m including 10 mm clearance. Hold retained; supervised recovery required if already below the floor')


def check_rows(model, rows, minimum):
    if minimum is None:
        return
    from preparation_kinematics import transforms
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 14 or not len(rows) or not np.isfinite(rows).all():
        raise ValueError('Invalid joint rows for gripper surface check')
    for index in range(0, len(rows), 512):
        check_frames(model, transforms(model, rows[index:index + 512]), minimum)


def check_path(model, rows, minimum):
    if minimum is None:
        return
    from preparation_kinematics import transforms
    rows = np.asarray(rows, dtype=float)
    check_rows(model, rows, minimum)
    # Sum of URDF translation lengths plus the verified hull radius bounds
    # every vertex displacement under every upstream joint rotation.
    radius = .5 + sum(np.linalg.norm(origin[:3, 3]) for _, _, origin, _, _ in model.joints)
    floor = minimum + MARGIN
    heights = lows(model, transforms(model, rows))
    values = np.min(np.stack([height for _, height in heights]), axis=0)

    def interval(a, ha, b, hb, depth):
        displacement = radius * np.abs(a - b).sum() * .5
        if min(ha, hb) - displacement >= floor:
            return
        if depth >= 16:
            raise ValueError('Cannot certify gripper clearance between trajectory samples')
        middle = (a + b) * .5
        frames = transforms(model, middle[None, :])
        check_frames(model, frames, minimum)
        hm = min(float(value[0]) for _, value in lows(model, frames))
        interval(a, ha, middle, hm, depth + 1)
        interval(middle, hm, b, hb, depth + 1)

    for a, ha, b, hb in zip(rows[:-1], values[:-1], rows[1:], values[1:]):
        interval(a, ha, b, hb, 0)



def require_binding(plan, source):
    if height_floor(plan) != height_floor(source):
        raise ValueError('Gripper surface constraint changed or is missing; plan again')


def verify_repair(model, predictions, plan, minimum):
    """Accept only bounded vertical task changes before smoothing and retiming."""
    metadata = plan.get('surface_repair')
    if minimum is None:
        if metadata is not None:
            raise ValueError('Unexpected surface repair')
        return predictions
    if not isinstance(metadata, dict) or metadata.get('version') != VERSION:
        raise ValueError('Surface repair binding required')
    rows = np.asarray(metadata.get('rows'), dtype=float)
    count = metadata.get('accepted_steps')
    if rows.shape != (32, 16) or not np.isfinite(rows).all() or type(count) is not int or not 1 <= count <= 32:
        raise ValueError('Invalid repaired prediction prefix')
    preserved_jaws = np.array_equal(rows[:count, [7, 15]], predictions[:count, [7, 15]])
    padded_tail = count == 32 or np.array_equal(rows[count:], np.broadcast_to(rows[count - 1], (32 - count, 16)))
    if not preserved_jaws or not padded_tail:
        raise ValueError('Surface repair changed gripper ordering or discarded prefix')
    slots = [0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14]
    if np.any(rows[:, slots] < model.limits[:, 0]) or np.any(rows[:, slots] > model.limits[:, 1]):
        raise ValueError('Surface repair exceeds joint limits')
    from preparation_kinematics import transforms
    before = transforms(model, predictions[:count, slots])
    after = transforms(model, rows[:count, slots])
    original_heights = lows(model, before)
    for side, offset in (('left', 0), ('right', 8)):
        a, b = before[side + '_gripper'], after[side + '_gripper']
        delta = b[:, :3, 3] - a[:, :3, 3]
        cosine = (np.einsum('nij,nij->n', a[:, :3, :3], b[:, :3, :3]) - 1) * .5
        angle = np.arccos(np.clip(cosine, -1, 1))
        if (np.linalg.norm(delta[:, :2], axis=1).max() > .001 + 1e-9
                or delta[:, 2].min() < -1e-9 or delta[:, 2].max() > .030 + 1e-9
                or angle.max() > math.radians(1) + 1e-9):
            raise ValueError('Surface repair exceeds vertical, horizontal or orientation bounds')
        safe = np.min(np.stack([height for name, height in original_heights if name.startswith(side + '_')]), axis=0) >= minimum + MARGIN
        if not np.array_equal(rows[:count, offset:offset + 7][safe], predictions[:count, offset:offset + 7][safe]):
            raise ValueError('Surface repair changed an already-clear hand')
    check_rows(model, rows[:, slots], minimum)
    return rows
