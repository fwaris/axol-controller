"""Independent upward-only margin recovery acceptance. No motor or planning imports."""
import math
import numpy as np
from arm_model import RATE
from tip_height import height_floor, MARGIN, gripper_lows, elbow_lows, check_elbows, check_elbow_path
from preparation_kinematics import all_tips, transforms

VERSION = 1
POLICY = 'upward_margin_v1'
SPLAY = 'elbow_splay_v1'
ENTRY_MARGIN = .002
SIDES = ('left', 'right')


def heights(model, frames):
    parts = gripper_lows(model, frames)
    return np.stack([np.min(np.stack([value for name, value in parts if name.startswith(side + '_')]), axis=0)
                     for side in SIDES], axis=-1)


def _entry(model, q, source, policy, entry_margin):
    table = height_floor(source)
    if table is None or source.get('surface_recovery_policy') != policy:
        raise ValueError('Matching enabled upward recovery support required')
    frames = transforms(model, np.asarray(q)[None, :])
    check_elbows(model, frames, table)
    initial = heights(model, frames)[0]
    if initial.min() < table + entry_margin:
        index=int(np.argmin(initial))
        raise ValueError(f'Recovery blocked: {SIDES[index]} gripper {initial[index]:.4f} m < starting limit {table+entry_margin:.4f} m; local supervised recovery required')
    affected = initial < table + MARGIN
    if not affected.any():
        raise ValueError('Gripper surfaces already clear the margin; choose the requested pose')
    return initial, affected


def entry(model, q, source):
    if source.get('surface_recovery_policy') == SPLAY:
        return _splay_entry(model, q, source)
    return _entry(model,q,source,POLICY,ENTRY_MARGIN)


def _validate_path(model, rows, source, policy, entry_margin, maximum_lift):
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 14 or not 2 <= len(rows) <= 1201 or not np.isfinite(rows).all():
        raise ValueError('Recovery requires a bounded complete trajectory of at most 10 seconds')
    initial, affected = _entry(model, rows[0], source,policy,entry_margin)
    check_elbow_path(model, rows, height_floor(source))
    floor = height_floor(source) + MARGIN
    lower = np.where(affected, initial - .000001, floor)
    frames = transforms(model, rows)
    values = heights(model, frames)
    if np.any(values < lower - 1e-10) or np.any(np.diff(values, axis=0) < -.000001):
        raise ValueError('Recovery must rise without lowering its starting surface envelope')
    for i, side in enumerate(SIDES):
        a = frames[side + '_gripper'][0]
        b = frames[side + '_gripper']
        delta = b[:, :3, 3] - a[:3, 3]
        angle = np.arccos(np.clip((np.einsum('ij,nij->n', a[:3, :3], b[:, :3, :3]) - 1.) * .5, -1., 1.))
        if (np.linalg.norm(delta[:, :2], axis=1).max() > .001 or delta[:, 2].min() < -.000001
                or delta[:, 2].max() > maximum_lift or angle.max() > math.radians(1)):
            raise ValueError('Recovery exceeds vertical, horizontal or orientation bounds')
        if affected[i]:
            if delta[-1, 2] < .008:raise ValueError('Recovery did not provide the required upward lift')
        elif not np.array_equal(rows[:, i*7:i*7+7], np.broadcast_to(rows[0, i*7:i*7+7], (len(rows), 7))):
            raise ValueError('Recovery changed an already-clear arm')
    if values[-1].min() < floor + .001:
        raise ValueError('Recovery destination does not clear the normal margin')
    radius = .5 + sum(np.linalg.norm(origin[:3, 3]) for _, _, origin, _, _ in model.joints)

    def interval(a, ha, b, hb, depth):
        displacement = radius * np.abs(a-b).sum() * .5
        if np.all(np.minimum(ha,hb)-displacement >= lower):return
        if depth >= 16:raise ValueError('Cannot certify upward recovery interpolation')
        middle = (a+b)*.5
        hm = heights(model, transforms(model, middle[None, :]))[0]
        if np.any(hm < lower-1e-10):raise ValueError('Recovery interpolation lowers the envelope')
        interval(a,ha,middle,hm,depth+1)
        interval(middle,hm,b,hb,depth+1)

    for a,ha,b,hb in zip(rows[:-1],values[:-1],rows[1:],values[1:]):
        interval(a,ha,b,hb,0)
    return initial, affected


def validate_path(model, rows, source):
    if source.get('surface_recovery_policy') == SPLAY:
        return _validate_splay(model, rows, source)
    return _validate_path(model,rows,source,POLICY,ENTRY_MARGIN,.012)


def require_binding(plan, action):
    policy = action.get('surface_recovery_policy')
    if (policy not in (POLICY, SPLAY) or plan.get('surface_recovery_policy') != policy
            or plan.get('preparation_profile') != 'surface_recovery'
            or plan.get('preparation_binding') != action.get('preparation_binding')
            or plan.get('preparation_preview', {}).get('surface_recovery_policy') != policy
            or plan.get('preparation_preview', {}).get('preparation_binding') != action.get('preparation_binding')
            or plan.get('request_id') != action.get('request_id')
            or not action.get('operator_direct') or any(name in plan for name in ('path16','policy','task','native_target'))):
        raise ValueError('Upward recovery plan/session binding mismatch')


def _check_live(controller, plan, target, policy, entry_margin):
    """Retain local deadlines/tracking and the bound for this explicit escape policy."""
    binding = plan.get('preparation_binding', {})
    if (plan.get('surface_recovery_policy') != policy or binding.get('operator_token') != controller.operator.token
            or controller.operator.mode != 'arms' or binding.get('arm_generation') != controller.state.generation
            or binding.get('arm_epoch') != controller.state.epoch or plan.get('model_id') != controller.backend.model.id):
        raise ValueError('Upward recovery authority changed')
    model = controller.backend.model
    initial, affected = _entry(model,plan['start'],plan,policy,entry_margin)
    frames = transforms(model, np.asarray([controller.state.measured, target]))
    check_elbows(model, frames, height_floor(plan))
    values = heights(model, frames)
    floor = height_floor(plan) + MARGIN
    strict = plan.get('_recovery_strict', False)
    if not strict and values.min() >= floor + .001:
        plan['_recovery_strict'] = strict = True
    # A quarter millimetre covers measured quantization; the policy entry bound still applies.
    lower = np.full(2, floor) if strict else np.where(affected, np.maximum(initial-.00025, height_floor(plan)+entry_margin), floor)
    violations = np.argwhere(values < lower-1e-9)
    if len(violations):
        row, side = violations[0]
        part, actual = min(((name, float(value[row])) for name, value in gripper_lows(model, frames)
                            if name.startswith(SIDES[side]+'_')), key=lambda item:item[1])
        source = 'measured' if row == 0 else 'next target'
        raise ValueError(f'Upward recovery {source} {part} is {actual:.4f} m; requires {lower[side]:.4f} m '
                         f'(start {initial[side]:.4f} m, tabletop {height_floor(plan):.4f} m); hold retained; inspect locally')


def check_live(controller,plan,target):
    if plan.get('surface_recovery_policy') == SPLAY:
        return _live_splay(controller, plan, target)
    return _check_live(controller,plan,target,POLICY,ENTRY_MARGIN)


def _complete(model, measured, plan, policy, entry_margin):
    _, affected = _entry(model,plan['start'],plan,policy,entry_margin)
    frames = transforms(model, np.asarray([plan['start'], measured]))
    floor = height_floor(plan) + MARGIN
    if min(values[1] for _, values in elbow_lows(model, frames)) < floor - 1e-9:
        return False
    if heights(model, frames)[1].min() < floor + .001:
        return False
    return all(not affected[i] or frames[side+'_gripper'][1,2,3]-frames[side+'_gripper'][0,2,3] >= .008
               for i,side in enumerate(SIDES))


def complete(model,measured,plan):
    if plan.get('surface_recovery_policy') == SPLAY:
        floor = height_floor(plan) + MARGIN
        return bool(np.all(_splay_heights(model, transforms(model, np.asarray([measured]))) >= floor))
    return _complete(model,measured,plan,POLICY,ENTRY_MARGIN)


def _splay_heights(model, frames):
    hands = np.min(np.stack([v for _, v in gripper_lows(model, frames)]), axis=0)
    return np.column_stack((hands, *(v for _, v in elbow_lows(model, frames))))


def _splay_entry(model, q, source):
    table = height_floor(source)
    if table is None or source.get('surface_recovery_policy') != SPLAY:
        raise ValueError('Matching scene height and elbow splay support required')
    floor = table + MARGIN
    frames = transforms(model, np.asarray(q)[None, :])
    initial = _splay_heights(model, frames)[0]
    affected = initial[1:] < floor
    if initial[1:].min() < floor - .015:
        raise ValueError('Elbow is more than 15 mm below the floor; local recovery required')
    if initial[0] < floor or not affected.any():
        raise ValueError('Elbow splay requires clear grippers and an elbow below the floor')
    return frames, initial, affected, floor


def _splay_geometry(model, frames, first, tolerance, lateral_tolerance=1e-6):
    for side, sign in zip(SIDES, (1., -1.)):
        a, b = first[side + '_gripper'][0], frames[side + '_gripper']
        angle = np.arccos(np.clip((np.einsum('ij,nij->n', a[:3, :3], b[:, :3, :3]) - 1.) * .5, -1., 1.))
        if np.linalg.norm(b[:, :3, 3] - a[:3, 3], axis=1).max() > tolerance or angle.max() > math.radians(1):
            raise ValueError('Elbow splay gripper pose left its bound')
        lateral = sign * (frames[side + '_e2'][:, 1, 3] - first[side + '_e2'][0, 1, 3])
        if lateral.min() < -lateral_tolerance or lateral.max() > .06 + lateral_tolerance:
            raise ValueError('Elbow splay exceeded its outward bound')
    return _splay_heights(model, frames)


def _validate_splay(model, rows, source):
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 14 or not 2 <= len(rows) <= 1441 or not np.isfinite(rows).all():
        raise ValueError('Invalid bounded elbow splay path')
    velocity = np.diff(rows, axis=0) * RATE
    acceleration = np.diff(np.vstack((np.zeros(14), velocity, np.zeros(14))), axis=0) * RATE
    if np.abs(velocity).max() > .05 + 1e-5 or np.abs(acceleration).max() > .05 + 1e-4:
        raise ValueError('Elbow splay exceeds slow recovery limits')
    tip_speed = np.linalg.norm(np.diff(all_tips(model, rows), axis=0), axis=2).max() * RATE
    if tip_speed > .01 + 1e-5:
        raise ValueError('Elbow splay exceeds the slow hand-tip limit')
    first, initial, affected, floor = _splay_entry(model, rows[0], source)
    lower = np.r_[floor, np.where(affected, initial[1:] - .000001, floor)]
    for i in range(2):
        if not affected[i] and np.any(rows[:, i*7:i*7+7] != rows[0, i*7:i*7+7]):
            raise ValueError('Elbow splay changed an already-clear arm')

    def inspect(samples):
        values = _splay_geometry(model, transforms(model, samples), first, .001)
        if np.any(values < lower - 1e-9):
            raise ValueError('Elbow splay lowered a protected surface')
        return values

    values = inspect(rows)
    if np.any(np.diff(values[:, 1:][:, affected], axis=0) < -1e-7) or np.any(values[-1, 1:][affected] < floor + .005 - 1e-9):
        raise ValueError('Elbow splay must rise monotonically to a clear destination')
    radius = .5 + sum(np.linalg.norm(origin[:3, 3]) for _, _, origin, _, _ in model.joints)

    def certify(a, ha, b, hb, depth):
        if np.all(np.minimum(ha, hb) - radius * np.abs(a-b).sum() * .5 >= lower):
            return
        if depth >= 16:
            raise ValueError('Cannot certify elbow splay interpolation')
        mid = (a+b)*.5
        hm = inspect(mid[None,:])[0]
        certify(a,ha,mid,hm,depth+1)
        certify(mid,hm,b,hb,depth+1)

    for a,ha,b,hb in zip(rows[:-1],values[:-1],rows[1:],values[1:]):
        certify(a,ha,b,hb,0)
    return initial, affected


def _live_splay(controller, plan, target):
    binding = plan.get('preparation_binding', {})
    if (binding.get('operator_token') != controller.operator.token or controller.operator.mode != 'arms'
            or binding.get('arm_generation') != controller.state.generation
            or binding.get('arm_epoch') != controller.state.epoch or plan.get('model_id') != controller.backend.model.id):
        raise ValueError('Elbow splay authority changed')
    model = controller.backend.model
    first, initial, affected, floor = _splay_entry(model, plan['start'], plan)
    frames = transforms(model, np.asarray([controller.state.measured, target]))
    values = _splay_geometry(model, frames, first, .002, .001)
    strict = np.asarray(plan.get('_splay_strict', ~affected))
    strict = strict | (values[:, 1:].min(axis=0) >= floor + .001)
    plan['_splay_strict'] = strict.tolist()
    lower = np.r_[floor, np.where(strict, floor, np.maximum(initial[1:] - .00025, floor - .015))]
    if np.any(values < lower - 1e-9):
        raise ValueError('Elbow splay fell below its live clearance bound; hold retained')
