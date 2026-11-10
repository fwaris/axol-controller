"""Independent Cartesian preview binding and FK audit; grants no authority."""
import math
import numpy as np


def execution_mode(request):
    """Negotiate Cartesian execution separately from its fixed pose contract."""
    if type(request.get('cartesian_execution_version')) is not int or request['cartesian_execution_version'] != 1:
        raise ValueError('Matching negotiated Cartesian execution support required')
    from sequential_cycle import strategy
    if strategy(request): return 'observe_move_hold_v1'
    continuous = request.get('continuity_version')
    cartesian = request.get('cartesian_continuity_version')
    if continuous is None and cartesian is None and request.get('splice') is None:
        return 'single_chunk_v1'
    if type(continuous) is int and continuous == 1 and type(cartesian) is int and cartesian == 1:
        return 'continuous_v1'
    raise ValueError('Matching continuous Cartesian execution support required')


def poses(rows):
    rows = np.asarray(rows, dtype=float)
    if rows.shape[-1] != 20 or not np.isfinite(rows).all():
        raise ValueError('Expected finite twenty-channel Cartesian values')
    output = np.broadcast_to(np.eye(4), rows.shape[:-1] + (2, 4, 4)).copy()
    for side in range(2):
        start = side * 10
        x = rows[..., start+3:start+6]
        y = rows[..., start+6:start+9]
        n = np.linalg.norm(x, axis=-1, keepdims=True)
        if np.any(n < 1e-8): raise ValueError('Degenerate Cartesian orientation')
        x = x / n
        y = y - np.sum(x*y, axis=-1, keepdims=True)*x
        n = np.linalg.norm(y, axis=-1, keepdims=True)
        if np.any(n < 1e-8): raise ValueError('Degenerate Cartesian orientation')
        y = y / n
        output[..., side, :3, :3] = np.stack((x, y, np.cross(x, y)), axis=-1)
        output[..., side, :3, 3] = rows[..., start:start+3]
    return output


def bind(value, observation, model):
    if not isinstance(value, dict): raise ValueError('Missing Cartesian preview binding')
    if (value.get('version') != 1 or value.get('representation') != 'axol_cartesian_tools_v1'
        or value.get('geometry_id') != model.id or value.get('observation_id') != observation['id']
        or value.get('capture_time_s') != observation['seen']
        or not isinstance(value.get('contract_id'), str) or len(value['contract_id']) != 64):
        raise ValueError('Cartesian preview observation/geometry mismatch')
    rows = np.asarray(value['actions'], dtype=float)
    anchor = np.asarray(value['anchor'], dtype=float)
    if rows.shape != (32, 20) or anchor.shape != (20,):
        raise ValueError('Cartesian preview shape mismatch')
    transforms = poses(anchor)
    poses(rows)
    state = np.asarray(observation['state'])
    frames = model.transforms(np.r_[state[:7], state[8:15]])
    for side, name, jaw in ((0, 'left', 7), (1, 'right', 15)):
        if (np.max(np.abs(transforms[side] - frames[name + '_gripper'])) > 1e-6
                or abs(anchor[side*10+9] - state[jaw]) > 1e-6):
            raise ValueError('Cartesian preview anchor differs from robot FK')
    return value


def audit(value, binding, observation, model, execution='preview_only'):
    bind(binding, observation, model)
    if (not isinstance(value, dict) or value.get('binding') != binding
            or value.get('version') != 1 or value.get('execution') != execution):
        raise ValueError('Cartesian preview result binding changed')
    rows = np.asarray(value['resolved_actions'], dtype=float)
    if rows.shape != (32, 16) or not np.isfinite(rows).all():
        raise ValueError('Invalid Cartesian IK result')
    count=value.get('resolved_steps',32)
    if type(count) is not int or not 1<=count<=32 or not np.array_equal(rows[count:],np.tile(rows[count-1],(32-count,1))):
        raise ValueError('Invalid Cartesian resolved prefix padding')
    audit_rows(rows, binding, model, target_steps=count)


def audit_rows(rows, binding, model, fraction=None, target_steps=32, approach_origin=None):
    if type(target_steps) is not int or not 1<=target_steps<=32:
        raise ValueError('Invalid Cartesian resolved prefix count')
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 16 or not 1 <= len(rows) <= 32 or not np.isfinite(rows).all():
        raise ValueError('Invalid Cartesian correction rows')
    expected = poses(binding['anchor']) @ poses(binding['actions'])
    original = np.array(binding['actions'],dtype=float,copy=True)
    if fraction is not None:
        if len(rows)!=1 or type(fraction) not in (int,float) or fraction not in (.75,.5,.25,.125,.0625,.03125,.015625):
            raise ValueError('Invalid Cartesian approach fraction')
        from task_surface_retarget import _quaternion, _rotation
        anchors=poses(binding['anchor'])
        jaws=[binding['anchor'][9],binding['anchor'][19]]
        if approach_origin is not None:
            origin=np.asarray(approach_origin,dtype=float)
            if origin.shape!=(16,) or not np.isfinite(origin).all():
                raise ValueError('Invalid Cartesian committed approach origin')
            frames=model.transforms(np.r_[origin[:7],origin[8:15]])
            anchors=np.asarray([frames['left_gripper'],frames['right_gripper']])
            jaws=origin[[7,15]]
        for side in range(2):
            origin=anchors[side]
            target=expected[0,side]
            target[:3,3]=origin[:3,3]+fraction*(target[:3,3]-origin[:3,3])
            qa,qb=_quaternion(origin[:3,:3]),_quaternion(target[:3,:3])
            if np.dot(qa,qb)<0:qb=-qb
            q=(1-fraction)*qa+fraction*qb
            target[:3,:3]=_rotation(q/np.linalg.norm(q))
            original[0,side*10+9]=jaws[side]
    for index, row in enumerate(rows):
        target_index=min(index,target_steps-1)
        q = np.r_[row[:7], row[8:15]]
        model.validate(q)
        frames = model.transforms(q)
        for side, name, jaw in ((0, 'left', 7), (1, 'right', 15)):
            actual = frames[name + '_gripper']
            desired = expected[target_index, side]
            delta = actual[:3, 3] - desired[:3, 3]
            angle = math.acos(np.clip((np.trace(desired[:3, :3].T @ actual[:3, :3])-1)/2, -1, 1))
            if (np.linalg.norm(delta[:2]) > .001001 or not -.001001 <= delta[2] <= .201001
                    or angle > math.radians(5) + 1e-5
                    or abs(row[jaw] - np.clip(original[target_index, side*10+9], 0, 1)) > 1e-8):
                raise ValueError(f'Cartesian preview IK correction exceeds bounds at step {index}, {name}')
