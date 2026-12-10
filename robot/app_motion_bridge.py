"""Authenticated numerical RPC to the desktop; independent acceptance stays here.

This module has no motor imports or execution authority. Missing app transport
fails the request instead of silently generating another motion on the robot.
"""
import base64
import gzip
import hashlib
import io
import json
import math
import os
import re
import socket
import struct
import time
import numpy as np

MAGIC=b'AXOLMOTION1\n'
MAX_COMPRESSED=16*1024*1024
MAX_DECODED=32*1024*1024
MAX_TASK_UPLOAD=4*1024*1024


def read_exact(stream,count):
    chunks=[]
    while count:
        chunk=stream.recv(min(count,65536))
        if not chunk:
            raise ValueError('App planning connection closed')
        chunks.append(chunk)
        count-=len(chunk)
    return b''.join(chunks)


def send_frame(stream,value):
    raw=json.dumps(value,allow_nan=False,separators=(',',':')).encode()
    if len(raw)>MAX_DECODED:raise ValueError('App planning request exceeds its size bound')
    payload=gzip.compress(raw,compresslevel=1)
    if len(payload)>MAX_COMPRESSED:raise ValueError('App planning request exceeds its compressed size bound')
    stream.sendall(struct.pack('>I',len(payload))+payload)


def receive_frame(stream):
    length=struct.unpack('>I',read_exact(stream,4))[0]
    if not 0<length<=MAX_COMPRESSED:raise ValueError('App planning response exceeds its size bound')
    with gzip.GzipFile(fileobj=io.BytesIO(read_exact(stream,length))) as compressed:
        raw=compressed.read(MAX_DECODED+1)
    if len(raw)>MAX_DECODED:raise ValueError('App planning response exceeds its decoded size bound')
    return json.loads(raw,parse_constant=lambda value:(_ for _ in ()).throw(ValueError('Non-finite planning response')))


PATH_ENCODING = 'f64le-delta3-byteplanes-v1'


def unpack_table_path(plan):
    if not isinstance(plan, dict) or 'packed_path' not in plan:
        return
    packed = plan['packed_path']
    if ('path' in plan or not isinstance(packed, dict) or packed.get('encoding') != PATH_ENCODING
            or type(packed.get('rows')) is not int or not 2 <= packed['rows'] <= 72001):
        raise ValueError('Invalid packed Table ready trajectory')
    count = packed['rows']
    size = count * 14 * 8
    data = packed.get('data')
    if not isinstance(data, str) or len(data) != 4 * ((size + 2) // 3):
        raise ValueError('Invalid packed trajectory length')
    raw = base64.b64decode(data, validate=True)
    if len(raw) != size:
        raise ValueError('Invalid packed trajectory length')
    planes = np.frombuffer(raw, dtype=np.uint8).reshape(14, 8, count)
    words = planes.transpose(0, 2, 1).copy().view('<u8').reshape(14, count)
    for _ in range(3):
        np.cumsum(words, axis=1, dtype=np.uint64, out=words)
    path = words.view('<f8').T
    if not np.isfinite(path).all():
        raise ValueError('Non-finite packed trajectory')
    plan['path'] = path.tolist()
    del plan['packed_path']


def digest(request,profile,plan):
    result=hashlib.sha256(request.encode()+b'\0'+profile.encode())
    for name in ('path','path16','velocity16','acceleration16'):
        if name in plan:
            values=np.asarray(plan[name],dtype='<f8')
            if values.ndim!=2 or not np.isfinite(values).all():raise ValueError('Invalid app trajectory dataset')
            values=np.where(values==0.,0.,values).astype('<f8')
            result.update(struct.pack('<ii',*values.shape))
            result.update(values.tobytes())
    return result.hexdigest()


def _rows(value,columns,maximum):
    from arm_model import vector
    if not isinstance(value,list) or not 2<=len(value)<=maximum:raise ValueError('Invalid app trajectory sample count')
    return np.asarray([vector(row,columns) for row in value])


from sdk_collision import sdk_validate_rest



def _task_prefix(model,source,predictions,plan,native):
    """Independently bind a stopped short move to the first meaningful model row."""
    prefix=plan.get('task_prefix')
    if not isinstance(prefix,dict) or type(prefix.get('version')) is not int or prefix['version']!=1:
        raise ValueError('Unsupported bounded task prefix')
    step=prefix.get('step');scale=prefix.get('scale')
    first=next((i for i,q in enumerate(predictions) if np.max(np.abs(q-source))>1e-6),None)
    if type(step) is not int or step!=first or type(scale) not in (int,float) or not math.isfinite(scale) or not 0<scale<=1:
        raise ValueError('Task prefix must use the first meaningful prediction and a bounded scale')
    from native_actions import validate_native
    validate_native(model,source.tolist())
    validate_native(model,predictions[step].tolist())
    if len(native)!=721 or plan.get('duration')!=6.:
        raise ValueError('Task prefix exceeds its six-second bound')
    delta=(predictions[step]-source)*scale
    u=np.arange(721)/720.
    blend=u**3*(10.+u*(-15.+6.*u))
    velocity=30.*u**2*(1.-u)**2/6.
    acceleration=60.*u*(1.-u)*(1.-2.*u)/36.
    expected=(source+blend[:,None]*delta,velocity[:,None]*delta,acceleration[:,None]*delta)
    actual=(native,np.asarray(plan.get('velocity16')),np.asarray(plan.get('acceleration16')))
    for value,wanted in zip(actual,expected):
        if value.shape!=wanted.shape or not np.allclose(value,wanted,atol=1e-9,rtol=0.):
            raise ValueError('Task prefix departed from its original bounded trajectory')
    return expected[0][-1]


from functools import lru_cache

@lru_cache(maxsize=1)
def solved_validator_revision():
    """Identify the common numerical acceptance code and calibrated surface data."""
    from pathlib import Path
    import hashlib
    source = Path(__file__).parent
    digest = hashlib.sha256()
    for name in "app_motion_bridge.py arm_model.py arm_validation.py cartesian_preview.py continuous_trajectory.py jetson_cartesian.py native_actions.py pose_scene_override.py preparation_geometry.json preparation_geometry.py preparation_kinematics.py sdk_collision.py sequential_cycle.py task_surface_retarget.py task_trajectory.py tip_height.py task_completion.py".split():
        data = (source / name).read_bytes().replace(b"\r\n", b"\n")
        digest.update(name.encode("ascii") + b"\0" + data + b"\0")
    return digest.hexdigest()


def solved_sweep_margins(model, path):
    radius = .5 + sum(np.linalg.norm(origin[:3, 3]) for _, _, origin, _, _ in model.joints)
    edges = radius * np.abs(np.diff(path, axis=0)).sum(axis=1)
    return np.maximum(np.r_[0., edges], np.r_[edges, 0.])


def accept_plan(model,solver,request,request_text,profile,plan,context,*,stages=None,expected_planner="fsharp",sdk_checks=None):
    last = time.perf_counter()
    def mark(name):
        nonlocal last
        if stages is not None:
            now = time.perf_counter()
            stages[name] = now - last
            last = now
    from arm_model import RATE,MAX_VEL,MAX_ACCEL,MAX_TIP_SPEED,vector
    from preparation_geometry import Envelope,normalization_reference,validate_forward_carry,require_carry_policy
    from sdk_collision import sdk_validate
    from preparation_kinematics import validate,validate_measurement_span,all_tips,check_sampled_cross_arm_path
    from native_actions import ARM_SLOTS,GRIP_SLOTS,LINKS,workspace,check_table,task_workspace,policy_target,policy_commands,projected_task_target,GRIPPER_TARGET_POLICY,TASK_EXECUTION_POLICY,JOINT_TARGET_POLICY,TASK_OBSERVATION_TIMEOUT,TASK_OBSERVATION_RESERVE
    check_body, check_rest = (sdk_validate, sdk_validate_rest) if sdk_checks is None else sdk_checks
    action=request['action'];kind=action['kind']
    from pose_scene_override import validate_plan
    validate_plan(action,plan,context)
    if kind!='surface_recovery' and isinstance(plan,dict) and ('surface_recovery_policy' in plan or plan.get('preparation_profile')=='surface_recovery'):
        raise ValueError('Recovery metadata is forbidden on ordinary motion')
    if not isinstance(plan,dict) or plan.get('model_id')!=model.id:
        raise ValueError('App planning model identity mismatch')
    if kind=='task_visualization':
        links=np.asarray(plan.get('links'))
        if plan.get('visualization_only') is not True or any(key in plan for key in ('path','path16','digest','id')):
            raise ValueError('Display geometry must carry no executable plan')
        if links.shape!=(33,18,3) or not np.isfinite(links).all() or np.abs(links).max()>3:
            raise ValueError('Invalid app display geometry')
        display_actions=action['actions']
        if action.get('cartesian') is not None:
            from cartesian_preview import audit
            binding=action['cartesian']
            observation=dict(id=binding.get('observation_id'),seen=binding.get('capture_time_s'),state=action['state'])
            if display_actions!=binding['actions']:raise ValueError('Cartesian preview actions changed')
            audit(plan.get('cartesian_ik'),binding,observation,model)
            display_actions=plan['cartesian_ik']['resolved_actions']
        states=[vector(action['state'],16)]+[vector(row,16) for row in display_actions]
        if len(states)!=33 or any(np.abs(row).max()>100. for row in states):raise ValueError('Invalid original display values')
        expected=[]
        for row in states:
            q=row[ARM_SLOTS];frames=model.transforms(q);tips=model.tips(q)
            expected.append([frames[n][:3,3].tolist() for n in LINKS[:8]]+[tips[0].tolist()]+[frames[n][:3,3].tolist() for n in LINKS[8:]]+[tips[1].tolist()])
        if not np.allclose(links,expected,atol=1e-6,rtol=0.):raise ValueError('App display geometry does not match the original actions')
        return plan
    if plan.get('planner')!=expected_planner or plan.get('collision_profile')!=profile:
        raise ValueError('App collision profile mismatch')
    if plan.get('digest')!=digest(request_text,profile,plan):raise ValueError('App plan/request integrity mismatch')
    cartesian=action.get('cartesian')
    if cartesian is not None:
        from cartesian_preview import audit, execution_mode
        if (kind!='task_policy'
                or action.get('observation_id')!=cartesian.get('observation_id')
                or action['actions']!=cartesian['actions']):
            raise ValueError('Cartesian execution requires a bound observation')
        audit(plan.get('cartesian_ik'),cartesian,
              dict(id=action['observation_id'],seen=cartesian['capture_time_s'],state=action['state']),
              model,execution_mode(action))
        action=dict(action,actions=plan['cartesian_ik']['resolved_actions'])
    elif plan.get('cartesian_ik') is not None:
        raise ValueError('Unexpected Cartesian execution metadata')
    from preparation_geometry import DEFAULT_POSE_POLICY, DEFAULT_PROFILES, TABLE_PROFILES, scene_default_pose_target, gripper_bottoms
    default=kind in DEFAULT_PROFILES
    preparation=kind in ('preparation_raise','preparation_unfold') or default
    maximum=72001 if preparation else 18001
    path=_rows(plan.get('path'),14,maximum)
    mark('binding_and_path_read_seconds')
    from tip_height import height_floor, require_binding, check_path, verify_repair
    require_binding(plan, action)
    if plan.get('raised_ready_policy') is not None:
        from raised_ready import validate as validate_raised_ready
        validate_raised_ready(model,path,action,plan)
        if plan.get('rest_contact_threshold')!=context.get('default_contact_threshold') or not context.get('default_contact_threshold',0)>0:
            raise ValueError('Raised ready contact guard mismatch')
    elif kind=='surface_recovery':
        from surface_recovery import validate_path,require_binding as require_recovery
        require_recovery(plan,action)
        validate_path(model,path,action)
    elif plan.get('pose_retraction') is not None:
        from pose_retraction import validate as validate_retraction
        validate_retraction(model,path,action,plan)
    elif kind=='task_policy' and action.get('solved_joint_version')==1:
        from tip_height import check_arm_surface_path
        from task_surface_retarget import PATH_RESERVE
        floor=height_floor(action)
        if floor is not None: check_arm_surface_path(model,path,floor+PATH_RESERVE)
    elif kind=='task_policy' and action.get('surface_retarget_policy') is not None and height_floor(action) is not None:
        from task_surface_retarget import check_task_path
        check_task_path(model,path,height_floor(action),action,plan)
    else:check_path(model, path, height_floor(action))
    if expected_planner == 'axol_jetson' and height_floor(action) is not None:
        from tip_height import check_arm_surface_path
        check_arm_surface_path(model, path, height_floor(action))
    mark('surface_seconds')
    if plan.get('rate')!=RATE or abs(float(plan.get('duration',-1))-(len(path)-1)/RATE)>1e-9:
        raise ValueError('App trajectory timing mismatch')
    if np.any(path<model.limits[:,0]-1e-5) or np.any(path>model.limits[:,1]+1e-5):
        raise ValueError('App trajectory exceeds joint bounds')
    velocity=np.diff(path,axis=0)*RATE
    # Continuous joins start with the validated previous trajectory's velocity.
    # Retain the same acceleration bounds at both boundaries and internally.
    incoming=vector(action['splice']['v'],16)[ARM_SLOTS] if kind=='task_policy' and action.get('splice') is not None else np.zeros(14)
    acceleration=np.diff(np.vstack((incoming[None,:],velocity,np.zeros((1,14)))),axis=0)*RATE
    tips=all_tips(model,path)
    if abs(velocity).max(initial=0)>MAX_VEL+1e-5 or abs(acceleration).max(initial=0)>MAX_ACCEL+1e-4:
        raise ValueError('App trajectory exceeds joint velocity/acceleration limits')
    if np.linalg.norm(np.diff(tips,axis=0),axis=2).max(initial=0)*RATE>MAX_TIP_SPEED+1e-5:
        raise ValueError('App trajectory exceeds hand-tip speed limits')
    mark('arm_dynamics_and_tip_fk_seconds')
    if preparation:
        require_carry_policy(action.get('carry_policy'))
        require_carry_policy(action.get('preparation_binding',{}).get('carry_policy'))
        require_carry_policy(plan.get('carry_policy'))
        require_carry_policy(plan.get('preparation_preview',{}).get('carry_policy'))
        envelope=Envelope(model)
        measured=vector(request['start'],14)
        start,span,minimum,bottoms,normalization=normalization_reference(model,envelope,measured)
        if not np.array_equal(path[0],start):raise ValueError('App preparation begins at another pose')
        goal=path[-1]
        table=None
        if plan.get('pose_retraction') is not None and (kind not in TABLE_PROFILES or plan.get('rest_contact_threshold')!=context.get('default_contact_threshold') or not context.get('default_contact_threshold',0)>0):
            raise ValueError('Lift-first retraction contact guard mismatch')
        if kind=='preparation_raise':
            validate_forward_carry(model,goal)
        elif default:
            if any(value != DEFAULT_POSE_POLICY for value in (action.get('default_pose_policy'),action.get('preparation_binding',{}).get('default_pose_policy'),plan.get('default_pose_policy'),plan.get('preparation_preview',{}).get('default_pose_policy'))):
                raise ValueError('Matching compact default-pose support required')
            location=action['preparation_binding'].get('location')
            if (location=='unmodeled_scene' and action.get('operator_direct') is not True) or location not in ('away_from_table','at_table','unmodeled_scene') or (location=='at_table')!=('workspace' in action):raise ValueError('Confirm the current default-pose workspace')
            if not np.allclose(goal,scene_default_pose_target(kind, model, action),atol=1e-10,rtol=0.):raise ValueError('Default pose target changed')
            if expected_planner == "axol_jetson" and plan.get("table_ready_goal_height") != action.get("table_ready_goal_height"):
                raise ValueError("Jetson Table Ready completion height changed")
            minimum=None
            target_bottoms=gripper_bottoms(model,envelope,goal)
            bottoms={name:min(height,target_bottoms[name]) for name,height in bottoms.items()}
            if location=='at_table':table=workspace(action['workspace'])
            if kind=='preparation_default_vr' and plan.get('rest_contact_threshold')!=context.get('default_contact_threshold'):raise ValueError('VR ready contact guard changed')
        else:
            from preparation_geometry import asset
            state=asset('training_ready_pose.json', model.id)['native_state']
            if not np.allclose(goal,state[:7]+state[8:15],atol=1e-10,rtol=0.):raise ValueError('Recorded training target changed')
            minimum=None
            table=workspace(action['workspace'])
        names=[name for name,_ in envelope.boxes]
        floor=float(envelope.boxes_at(start)[names.index('base')][:,2].min())
        if kind=='preparation_unfold':bottoms={name:floor+.02 for name in bottoms}
        if default:bottoms={name:min(height,floor+.02) for name,height in bottoms.items()}
        limits=dict(forward=max(max(envelope.bounds(q)[3] for q in span),envelope.bounds(goal)[3])+.02,
                    side=float(action.get('side_limit',1.))-.02,rear=float(action.get('rear_limit',.9))-.02,floor=floor)
        if not .1<=limits['side']<=.98 or not .1<=limits['rear']<=.88:raise ValueError('App preparation changed the confirmed corridor')
        from pose_scene_override import route_constraints
        limits,bottoms=route_constraints(action,limits,bottoms)
        validate_measurement_span(model,envelope,span,limits,minimum,table,minimum_grippers=bottoms)
        check_body(solver,span)
        bounds=validate(model,envelope,path,limits,minimum,table,minimum_grippers=bottoms)
        if 'pose_depth_grid' in action:
            from pose_obstacles import check_path as check_depth_path
            if kind not in TABLE_PROFILES or plan.get('depth_request') != action.get('request_id'):
                raise ValueError('Matching depth-aware Table ready planner required')
            check_depth_path(model,envelope,span,action['pose_depth_grid'],action['request_id'])
            check_depth_path(model,envelope,path,action['pose_depth_grid'],action['request_id'])
        preview=plan.get('preparation_preview',{})
        stage_end_times=preview.get('stages')
        if not isinstance(stage_end_times,list) or not 1<=len(stage_end_times)<=512 or any(type(x) not in (int,float) or not math.isfinite(x) for x in stage_end_times):
            raise ValueError('Invalid app preparation stages')
        durations=np.diff([0.]+stage_end_times)
        if np.any(durations<=0) or durations.max()>150.+1e-8 or abs(stage_end_times[-1]-plan['duration'])>1e-8 or plan['duration']+.2*(len(stage_end_times)-1)>600.+1e-8:
            raise ValueError('App preparation exceeds stage/total duration limits')
        if plan.get('preparation_profile')!=kind or plan.get('preparation_binding')!=action.get('preparation_binding') or preview.get('preparation_binding')!=action.get('preparation_binding'):
            raise ValueError('App preparation session binding mismatch')
        indices=np.rint(np.arange(33)*(len(path)-1)/32.).astype(int)
        expected=[]
        for q in path[indices]:
            frames=model.transforms(q);hand=model.tips(q)
            expected.append([frames[n][:3,3].tolist() for n in LINKS[:8]]+[hand[0].tolist()]+[frames[n][:3,3].tolist() for n in LINKS[8:]]+[hand[1].tolist()])
        if not np.allclose(np.asarray(preview.get('links')),expected,atol=1e-6,rtol=0.):
            raise ValueError('App preview does not describe the submitted trajectory')
        if not math.isfinite(limits['forward']):
            limits=dict(limits,forward=bounds['forward']+.000001)
        preview.update(bounds=bounds,limits=limits,normalization=normalization,minimum_gripper_heights=bottoms or {})
    elif kind in ('task_policy','task_return','policy'):
        native=_rows(plan.get('path16'),16,maximum)
        if len(native)!=len(path) or not np.array_equal(native[:,ARM_SLOTS],path):raise ValueError('Native/app arm channel mismatch')
        if np.any(native[:,GRIP_SLOTS]<0) or np.any(native[:,GRIP_SLOTS]>1):raise ValueError('App gripper target exceeds native bounds')
        table_mode,table=task_workspace(action,kind)
        if plan.get('table_mode','measured')!=table_mode or plan.get('workspace')!=table:
            raise ValueError('App task environment binding mismatch')
        if table_mode == 'measured':
            for q in path:
                model.cross_arm_clearance(q)
                check_table(model, q, table)
        else:
            check_sampled_cross_arm_path(model, path)
        mark('channels_and_workspace_clearance_seconds')
        source=vector(action['state'],16)
        if kind=='policy':
            if not isinstance(action.get('task'),str) or not 1<=len(action['task'].strip())<=2012:raise ValueError('A bounded nonempty task is required')
            if np.max(np.abs(source[ARM_SLOTS]-vector(request['start'],14)))>math.radians(.5):raise ValueError('Measured pose changed after policy observation')
        expected_start=source
        if kind=='task_return':
            expected_end=source.copy();expected_end[ARM_SLOTS]=vector(action['target'],14)
        else:
            raw_predictions=np.asarray([vector(row,16) for row in action['actions']])
            solved=action.get('solved_joint_version')==1
            if raw_predictions.shape!=((action['solved_count'] if solved else 32),16):raise ValueError('Invalid original prediction dimensions')
            projection=plan.get('gripper_target_policy')
            if projection not in (None,GRIPPER_TARGET_POLICY):raise ValueError('Unsupported gripper target policy')
            if np.any((raw_predictions[:,GRIP_SLOTS]<0)|(raw_predictions[:,GRIP_SLOTS]>1)) and projection!=GRIPPER_TARGET_POLICY:
                raise ValueError('App must identify bounded gripper command projection')
            operator_task=kind=='task_policy' and action.get('operator_direct') is True
            bounded=action.get('task_execution_policy')==TASK_EXECUTION_POLICY and operator_task
            # Correct only explicitly negotiated model predictions before binding
            # the selected target. Every motor sample retains strict native limits.
            # Legacy bounded prefixes may discard finite unused tail rows below.
            joint_projection=action.get('joint_target_policy')
            if joint_projection is not None:
                if not bounded or joint_projection!=JOINT_TARGET_POLICY or plan.get('joint_target_policy')!=JOINT_TARGET_POLICY:
                    raise ValueError('Matching explicit task joint projection required')
                predictions=np.asarray([projected_task_target(model,row) for row in action['actions']])
                corrections=int(np.count_nonzero(predictions[:,ARM_SLOTS]!=raw_predictions[:,ARM_SLOTS]))
                if type(plan.get('joint_correction_count')) is not int or plan['joint_correction_count']!=corrections:
                    raise ValueError('App joint correction count does not match original predictions')
            else:
                if any(key in plan for key in ('joint_target_policy','joint_correction_count')):
                    raise ValueError('Unexpected task joint projection metadata')
                predictions=np.asarray([policy_commands(row) if bounded and 'task_prefix' in plan else policy_target(model,row) for row in action['actions']])
            approach_start = source if bounded and action.get('splice') is None else None
            if solved:
                if not np.array_equal(predictions,raw_predictions) or plan.get("surface_repair") is not None:
                    raise ValueError("Solved angles or grippers changed")
            else:
                predictions=verify_repair(model,predictions,plan,height_floor(action),approach_start,action)
            if cartesian is not None:
                from cartesian_preview import audit_rows
                repair=plan.get('surface_repair',{})
                count=repair.get('accepted_steps',32)
                if type(count) is not int or not 1<=count<=32:
                    raise ValueError('Invalid Cartesian correction prefix')
                audit_rows(predictions[:count],cartesian,model,repair.get('approach_scale'),
                           target_steps=plan['cartesian_ik'].get('resolved_steps',32),
                           approach_origin=(action.get('splice') or {}).get('q'))
            if operator_task:
                import uuid
                uuid.UUID(action.get('operator_token',''))
            elif np.max(np.abs(predictions[:,8:15]-source[8:15]))>1e-4 or np.max(np.abs(predictions[:,15]-source[15]))>.001:
                raise ValueError('Prediction must leave the right arm and gripper parked')
            if action.get('task_execution_policy') is not None and not bounded:
                raise ValueError('Explicit matching bounded task intent required')
            from sequential_cycle import strategy
            sequential=strategy(action)
            if sequential != strategy(plan): raise ValueError('Sequential strategy binding mismatch')
            continuous=action.get('continuity_version') is not None
            if continuous and not bounded:raise ValueError('Continuous trajectory requires explicit bounded intent')
            if bounded:
                if plan.get('task_execution_policy')!=TASK_EXECUTION_POLICY or (not continuous and (plan.get('fresh_after_hold') is not True or action.get('splice') is not None)):
                    raise ValueError('Bounded tasks must stop before fresh observations')
            elif any(key in plan for key in ('task_prefix','task_execution_policy','fresh_after_hold')):
                raise ValueError('Unexpected bounded task execution metadata')
            budget=action.get('observation_budget')
            if budget is not None:
                if not bounded or not isinstance(budget,dict):raise ValueError('Explicit bounded observation budget required')
                age=budget.get('age_seconds')
                from task_completion import cycle_limits
                max_age=cycle_limits(action.get('task_constraints') or action)['age_s']
                if type(budget.get('version')) is not int or budget['version']!=1 or type(age) not in (int,float) or not math.isfinite(age) or not 0<=age<max_age or type(budget.get('force_prefix')) is not bool:
                    raise ValueError('Invalid observation execution budget')
                if plan.get('observation_budget')!=budget:raise ValueError('Observation execution budget binding mismatch')
                if budget['force_prefix'] and not continuous and 'task_prefix' not in plan:raise ValueError('Stopped prefix required after transport validation')
                delivery=budget.get('delivery_reserve_seconds',0.)
                if type(delivery) not in (int,float) or not math.isfinite(delivery) or not 0<=delivery<=3:
                    raise ValueError('Invalid delivery and validation reserve')
                window=6. if 'task_prefix' in plan else min(24.,max_age-TASK_OBSERVATION_RESERVE-age-delivery)
                if plan['duration']>window+1e-9:
                    raise ValueError('Trajectory exceeds the observation planning window')
            elif 'observation_budget' in plan:raise ValueError('Unexpected observation execution budget')
            if continuous or sequential or solved:
                if plan.get('fresh_after_hold') is not (not continuous):raise ValueError('Continuous handoff metadata required')
                from continuous_trajectory import accept
                expected_end=accept(model,source,predictions,action,plan,sampled_tips=tips)
            else:
                if 'task_trajectory' in plan or 'continuity_version' in plan:raise ValueError('Unexpected continuous trajectory')
                expected_end=_task_prefix(model,source,predictions,plan,native) if 'task_prefix' in plan else predictions[-1]
        if kind.startswith('task_'):
            from task_trajectory import check_dynamics
            splice=action.get('splice')
            if splice is not None:
                expected_start=vector(splice['q'],16)
                if plan.get('start_at')!=splice.get('start_at'):raise ValueError('App task join clock mismatch')
            elif plan.get('start_at') is not None:raise ValueError('Unexpected app task join')
            if not np.allclose(native[0],expected_start,atol=1e-10,rtol=0.) or not np.allclose(native[-1],expected_end,atol=1e-10,rtol=0.):
                raise ValueError('App task changed the requested start or target')
            if not np.allclose(vector(plan.get('native_start'),16),native[0],atol=1e-10,rtol=0.) or not np.allclose(vector(plan.get('native_target'),16),native[-1],atol=1e-10,rtol=0.):
                raise ValueError('App task endpoint metadata mismatch')
            if plan.get('observation_id')!=action.get('observation_id'):raise ValueError('App task observation binding mismatch')
            derivatives=[_rows(plan.get(name),16,maximum) for name in ('velocity16','acceleration16')]
            if any(len(rows)!=len(path) for rows in derivatives):raise ValueError('Task derivative length mismatch')
            check_dynamics(native,*derivatives)
            if splice is not None:
                if not np.allclose(derivatives[0][0],vector(splice['v'],16),atol=1e-10,rtol=0.) or not np.allclose(derivatives[1][0],vector(splice['a'],16),atol=1e-10,rtol=0.):
                    raise ValueError('App task join derivatives mismatch')
            if np.linalg.norm(np.diff(tips,axis=0),axis=2).max(initial=0)*RATE>MAX_TIP_SPEED*.5+1e-6:raise ValueError('Task stopping reserve exceeded')
            if plan.get('run_id')!=action.get('run_id') or plan.get('returning')!=(kind=='task_return') or plan.get('task') is not True:raise ValueError('App task session binding mismatch')
            # F# omits an absent optional clock; retain the executor's explicit-null contract.
            plan.setdefault('start_at',None)
        else:
            if plan.get('policy') is not True or plan.get('observation_id')!=action.get('observation_id') or plan.get('task')!=action.get('task'):
                raise ValueError('App policy observation binding mismatch')
            if not np.allclose(native[0],source,atol=1e-10,rtol=0.):raise ValueError('App policy starts from another state')
            target=next((q for q in predictions if np.max(np.abs(q-source))>1e-6),None)
            if target is None:raise ValueError('Prediction contains no movement')
            delta=target-source;axis=int(np.argmax(np.abs(delta)))
            scales=(native[:,axis]-source[axis])/delta[axis]
            if np.any(scales< -1e-10) or np.any(scales>1.+1e-10) or not np.allclose(native,source+scales[:,None]*delta,atol=1e-9,rtol=0.):
                raise ValueError('App policy prefix departed from the original action')
    else:
        start,_=model.planning_pose(vector(request['start'],14),'start')
        if not np.array_equal(path[0],start):raise ValueError('App arm plan begins at another pose')
        environment=action.get('operator_environment')
        if environment is not None and (plan.get('operator_environment')!=environment or plan.get('workspace')!=action.get('workspace')):raise ValueError('App arm environment binding mismatch')
        table=workspace(action['workspace']) if 'workspace' in action else None
        for q in path:
            model.cross_arm_clearance(q)
            if table is not None:check_table(model,q,table)
        goal=path[-1]
        if kind=='joint':
            from arm_model import JOINTS
            side=action['side'];joint=action['joint'];delta=action['delta_rad']
            if side not in ('left','right') or joint not in JOINTS or type(delta) not in (int,float) or not math.isfinite(delta) or not 0<abs(delta)<=math.radians(5):raise ValueError('Invalid app joint step')
            index=(0 if side=='left' else 7)+JOINTS.index(joint)
            others=[j for j in range(14) if j!=index]
            if not np.all(path[:,others]==start[others]) or abs(goal[index]-start[index]-delta)>1e-10:raise ValueError('App joint step changed another joint')
        elif kind=='saved':
            target,_=model.planning_pose(vector(action['target'],14),'saved target')
            if action.get('model_id')!=model.id or not np.allclose(goal,target,atol=1e-10,rtol=0.):raise ValueError('App saved target mismatch')
        elif kind=='rest':
            target,_=model.planning_pose(vector(context['rest_target'],14),'rest target')
            if not np.allclose(goal,target,atol=1e-10,rtol=0.) or plan.get('baseline')!='vr_settled_rest':raise ValueError('App rest target mismatch')
            if plan.get('rest_contact_threshold')!=context['rest_contact_threshold'] or plan.get('native_reset')!=context.get('native_reset',False):raise ValueError('App reset contact guard mismatch')
            if context.get('native_reset') and (plan.get('reset_profile')!=context['reset_profile'] or plan['duration']>30.):raise ValueError('App reset configuration/playback limit mismatch')
        elif kind=='surface_recovery':
            if plan.get('rest_contact_threshold')!=context.get('default_contact_threshold') or not context.get('default_contact_threshold',0)>0:
                raise ValueError('Recovery SDK contact guard mismatch')
            preview=plan.get('preparation_preview',{})
            if (preview.get('profile')!='surface_recovery' or preview.get('start')!=path[0].tolist()
                or preview.get('target')!=goal.tolist() or preview.get('duration')!=plan['duration']
                or preview.get('stages')!=[plan['duration']]):raise ValueError('Recovery preview/timing mismatch')
            if preview.get('workspace')!=action.get('workspace'):raise ValueError('Recovery table binding mismatch')
            envelope=Envelope(model)
            limits=dict(forward=3.,side=.98,rear=.88)
            bounds=validate(model,envelope,path,limits,None,table)
            limits['forward']=bounds['forward']+.000001
            preview.update(bounds=bounds,limits=limits)
            links=np.asarray(preview.get('links'),dtype=float)
            expected=[]
            for index in range(33):
                q=path[round(index*(len(path)-1)/32)]
                frames=model.transforms(q);tips=model.tips(q)
                expected.append([frames[n][:3,3].tolist() for n in LINKS[:8]]+[tips[0].tolist()]+[frames[n][:3,3].tolist() for n in LINKS[8:]]+[tips[1].tolist()])
            if links.shape!=(33,18,3) or not np.allclose(links,expected,atol=1e-6,rtol=0.):raise ValueError('Recovery preview geometry mismatch')
        elif kind=='translate':
            from arm_validation import validate_translation_path
            validate_translation_path(plan['path'],model,start,action,request.get('extra_checks',True))
    mark('action_and_trajectory_checks_seconds')
    if action.get("solved_joint_version")==1:
        if expected_planner!="axol_jetson": raise ValueError("Solved motion requires local trajectory acceptance")
        # Each link moves at most radius * sum(|delta q|). At the nearest
        # endpoint (half interval), two moving links can close twice that gap.
        from task_completion import cycle_limits
        margins=solved_sweep_margins(model,path)+cycle_limits(action.get("task_constraints") or action)["extra_body_mm"]/1000.
        from preparation_kinematics import transforms,cross_arm_distances
        for i in range(0,len(path),256):
            section=path[i:i+256]
            gap=cross_arm_distances(transforms(model,section),tips[i:i+len(section)])
            required=.100+margins[i:i+len(section)]
            invalid=np.flatnonzero(gap<required)
            if len(invalid):
                j=invalid[0]
                raise ValueError(f"Cross-arm swept clearance at sample {i+j}: {gap[j]*1000:.2f} mm; requires {required[j]*1000:.2f} mm")
        check_body(solver,path,sweep_margin=margins)
    elif kind=='rest':check_rest(solver,path)
    else:check_body(solver,path)
    mark('sdk_collision_seconds')
    if kind=='task_policy':
        from task_completion import check_task_constraints
        check_task_constraints(model, action, plan)
        from task_surface_retarget import progress_summary
        progress=progress_summary(model,action,plan)
        if progress is not None:plan['approach_progress']=progress
    mark('progress_seconds')
    if kind in TABLE_PROFILES and action.get("raised_ready_policy") is None and action.get("table_ready_goal_height") is not None:
        plan["table_ready_goal_height"] = action["table_ready_goal_height"]
    return plan


def accept_desktop_task(request_text, payload, simulate):
    """Validate the uploaded samples against the robot-issued planning request."""
    from app_motion_model import collision_context, model_bundle

    began = time.perf_counter()
    if not 0 < len(payload) <= MAX_TASK_UPLOAD:
        raise ValueError("Desktop task upload exceeds its compressed size bound")
    with gzip.GzipFile(fileobj=io.BytesIO(payload)) as compressed:
        raw = compressed.read(8 * 1024 * 1024 + 1)
    if len(raw) > 8 * 1024 * 1024:
        raise ValueError("Desktop task upload exceeds its decoded size bound")
    plan = json.loads(raw, parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
    request = json.loads(request_text)
    if request.get("action", {}).get("kind") != "task_policy":
        raise ValueError("Desktop upload requires an issued task request")
    model, solver, _, _ = collision_context(simulate)
    profile = model_bundle(simulate)["profile_id"]
    ready = time.perf_counter()
    if request["action"].get("solved_joint_version")==1:
        from jetson_cartesian import solved_task
        return solved_task(model,solver,profile,request,plan)
    stages = {}
    accepted = accept_plan(model, solver, request, request_text, profile, plan, {}, stages=stages)
    accepted["_planner_timings"] = dict(
        desktop_submission=True, app_roundtrip_seconds=0., validation_stages=stages,
        robot_model_seconds=ready-began, robot_validation_seconds=time.perf_counter()-ready)
    return accepted


def plan_on_app(request,simulate=False):
    began=time.perf_counter()
    from app_motion_model import collision_context,model_bundle
    port=int(os.environ.get('AXOL_APP_PLANNER_PORT','0') or '0')
    token=os.environ.get('AXOL_APP_PLANNER_TOKEN','')
    if not 1<=port<=65535 or not re.fullmatch('[0-9a-f]{64}',token):
        raise ValueError('Authenticated app-side arm planner is unavailable; reconnect the updated app')
    model,solver,_,_=collision_context(simulate)
    bundle=model_bundle(simulate)
    model_ready=time.perf_counter()
    context={}
    from preparation_geometry import DEFAULT_PROFILES
    if request.get("action",{}).get("kind") in (*DEFAULT_PROFILES, "surface_recovery"):
        from sdk_reset import configured_rest_pose
        context["default_contact_threshold"]=configured_rest_pose(simulate)[1]
    if request.get('action',{}).get('kind')=='rest':
        from sdk_reset import vr_rest_baseline
        target,threshold=vr_rest_baseline(simulate)
        context=dict(rest_target=target.tolist(),rest_contact_threshold=threshold,native_reset=not simulate)
        if not simulate:
            from almond_axol.settings import load_store,shared_config
            from almond_axol.teleop.config import VRTeleopConfig
            from sdk_reset import validate_reset_config,reset_profile
            config=shared_config(VRTeleopConfig,'teleop','teleop',store=load_store())
            validate_reset_config(config)
            context['reset_profile']=reset_profile(config)
            context['rest_contact_threshold']=config.reset_torque_threshold
    context['validator_revision'] = solved_validator_revision()
    request_text=json.dumps(request,separators=(',',':'),allow_nan=False)
    with socket.create_connection(('127.0.0.1',port),timeout=5.) as stream:
        stream.settimeout(300.)
        stream.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        stream.sendall(MAGIC+token.encode('ascii'))
        if read_exact(stream,1)!=b'\1':raise ValueError('App planning authentication refused')
        send_frame(stream,dict(version=1,model=bundle,request=request_text,context=context,simulate=simulate,path_encoding=PATH_ENCODING))
        result=receive_frame(stream)
    if not isinstance(result,dict) or result.get('ok') is not True:
        raise ValueError(result.get('error','App arm planner failed') if isinstance(result,dict) else 'Invalid app planning response')
    unpack_table_path(result.get("plan"))
    received=time.perf_counter()
    stages = {}
    accepted=accept_plan(model,solver,request,request_text,bundle['profile_id'],result.get('plan'),context,stages=stages)
    accepted['_planner_timings']=dict(validation_stages=stages,desktop_plan_seconds=result.get('desktop_plan_seconds'),robot_model_seconds=model_ready-began,
        app_roundtrip_seconds=received-model_ready,robot_validation_seconds=time.perf_counter()-received)
    return accepted
