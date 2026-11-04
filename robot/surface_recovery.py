"""Independent upward-only margin recovery acceptance. No motor or planning imports."""
import math
import numpy as np
from tip_height import height_floor, MARGIN, lows
from preparation_kinematics import transforms

VERSION = 1
POLICY = 'upward_margin_v1'
ENTRY_MARGIN = .002
SIDES = ('left', 'right')


def heights(model, frames):
    parts = lows(model, frames)
    return np.stack([np.min(np.stack([value for name, value in parts if name.startswith(side + '_')]), axis=0)
                     for side in SIDES], axis=-1)


def _entry(model, q, source, policy, entry_margin):
    table = height_floor(source)
    if table is None or source.get('surface_recovery_policy') != policy:
        raise ValueError('Matching enabled upward recovery support required')
    initial = heights(model, transforms(model, np.asarray(q)[None, :]))[0]
    if initial.min() < table + entry_margin:
        index=int(np.argmin(initial))
        raise ValueError(f'Recovery blocked: {SIDES[index]} gripper {initial[index]:.4f} m < starting limit {table+entry_margin:.4f} m; local supervised recovery required')
    affected = initial < table + MARGIN
    if not affected.any():
        raise ValueError('Gripper surfaces already clear the margin; choose the requested pose')
    return initial, affected


def entry(model, q, source):
    return _entry(model,q,source,POLICY,ENTRY_MARGIN)


def _validate_path(model, rows, source, policy, entry_margin, maximum_lift):
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 14 or not 2 <= len(rows) <= 1201 or not np.isfinite(rows).all():
        raise ValueError('Recovery requires a bounded complete trajectory of at most 10 seconds')
    initial, affected = _entry(model, rows[0], source,policy,entry_margin)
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
    return _validate_path(model,rows,source,POLICY,ENTRY_MARGIN,.012)


def require_binding(plan, action):
    if (action.get('surface_recovery_policy') != POLICY or plan.get('surface_recovery_policy') != POLICY
            or plan.get('preparation_profile') != 'surface_recovery'
            or plan.get('preparation_binding') != action.get('preparation_binding')
            or plan.get('preparation_preview', {}).get('surface_recovery_policy') != POLICY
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
    values = heights(model, transforms(model, np.asarray([controller.state.measured, target])))
    floor = height_floor(plan) + MARGIN
    strict = plan.get('_recovery_strict', False)
    if not strict and values.min() >= floor + .001:
        plan['_recovery_strict'] = strict = True
    # A quarter millimetre covers measured quantization; the policy entry bound still applies.
    lower = np.full(2, floor) if strict else np.where(affected, np.maximum(initial-.00025, height_floor(plan)+entry_margin), floor)
    if np.any(values < lower-1e-9):
        raise ValueError('Upward recovery surface fell below its bound; hold retained; inspect locally')


def check_live(controller,plan,target):
    return _check_live(controller,plan,target,POLICY,ENTRY_MARGIN)


def _complete(model, measured, plan, policy, entry_margin):
    _, affected = _entry(model,plan['start'],plan,policy,entry_margin)
    frames = transforms(model, np.asarray([plan['start'], measured]))
    if heights(model, frames)[1].min() < height_floor(plan)+MARGIN+.001:return False
    return all(not affected[i] or frames[side+'_gripper'][1,2,3]-frames[side+'_gripper'][0,2,3] >= .008
               for i,side in enumerate(SIDES))


def complete(model,measured,plan):
    return _complete(model,measured,plan,POLICY,ENTRY_MARGIN)
