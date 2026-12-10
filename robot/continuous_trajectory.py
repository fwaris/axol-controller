"""Independent reconstruction and acceptance of app-generated continuous prefixes.

No trajectory search or motor authority. The app supplies the waypoint clock;
every smoothing bound, polynomial sample, derivative and stop is checked here.
"""
import math
import numpy as np
from native_actions import ARM_SLOTS, GRIP_SLOTS

VERSION=1

def _polynomial(first,last,duration,time):
    p,v,a=first;q,w,b=last
    t=np.asarray(time)[:,None]/np.asarray(duration)[:,None]
    d=np.asarray(duration)[:,None]
    c0=p;c1=v*d;c2=a*d*d*.5
    delta=q-c0-c1-c2;dv=w*d-c1-2*c2;da=b*d*d-2*c2
    c3=10*delta-4*dv+.5*da;c4=-15*delta+7*dv-da;c5=6*delta-3*dv+.5*da
    return (c0+t*(c1+t*(c2+t*(c3+t*(c4+t*c5)))) ,
            (c1+t*(2*c2+t*(3*c3+t*(4*c4+t*5*c5))))/d,
            (2*c2+t*(6*c3+t*(12*c4+t*20*c5)))/(d*d))

def _reference(source,rows,spans):
    positions=np.vstack((source,rows));spans=np.asarray(spans);times=np.r_[0.,np.cumsum(spans)]
    speeds=np.zeros_like(positions)
    before=np.diff(positions,axis=0)/spans[:,None]
    same=before[:-1]*before[1:]>0
    denom=before[:-1]+before[1:]
    speeds[1:-1]=np.divide(2*before[:-1]*before[1:],denom,out=np.zeros_like(denom),where=same)
    zeros=np.zeros_like(positions)
    def reference(at):
        at=np.clip(at,0.,times[-1]);edges=np.clip(np.searchsorted(times,at,side='left')-1,0,len(spans)-1)
        return _polynomial((positions[edges],speeds[edges],zeros[edges]),
                           (positions[edges+1],speeds[edges+1],zeros[edges+1]),spans[edges],at-times[edges])
    return reference

def reconstruct(source,rows,spans,offset,blend,splice,duration):
    reference=_reference(source,rows,spans)
    count=round(duration*120)+1;t=np.arange(count)/120.
    u=np.clip(t-(duration-1.),0.,1.);clock=np.where(t<=duration-1.,t,duration-1.+u-u**3+.5*u**4)
    q,v,a=reference(offset+clock)
    if splice is not None:
        mask=clock<blend;n=int(mask.sum())
        target=tuple(x[0] for x in reference(np.array([offset+blend])))
        start=tuple(np.asarray(splice[key]) for key in ('q','v','a'))
        jq,jv,ja=_polynomial(tuple(np.broadcast_to(x,(n,16)) for x in start),tuple(np.broadcast_to(x,(n,16)) for x in target),np.full(n,blend),clock[mask])
        q[mask]=jq;v[mask]=jv;a[mask]=ja
    speed=1-3*u*u+2*u**3;accel=-6*u+6*u*u
    return q,v*speed[:,None],a*speed[:,None]**2+v*accel[:,None]

def accept(model,source,predictions,action,plan,*,sampled_tips=None):
    from sequential_cycle import strategy, ordered_rows, validate_bounds
    sequential = strategy(action)
    if sequential:
        if not strategy(plan): raise ValueError('Sequential strategy binding mismatch')
        predictions = ordered_rows(source, predictions)
        from task_completion import cycle_limits
        validate_bounds(model, plan, sampled_tips=sampled_tips, limits=cycle_limits(action.get("task_constraints") or action))
    metadata=plan.get('task_trajectory')
    solved=action.get('solved_joint_version')==1
    if not sequential and not solved and (type(action.get('continuity_version')) is not int or action['continuity_version']!=VERSION or type(plan.get('continuity_version')) is not int or plan.get('continuity_version')!=VERSION):
        raise ValueError('Matching continuous trajectory support required')
    if not isinstance(metadata,dict) or type(metadata.get('version')) is not int or metadata['version']!=VERSION:
        raise ValueError('Invalid continuous trajectory metadata')
    rows=np.asarray(metadata.get('rows'));spans=np.asarray(metadata.get('segment_seconds'))
    expected_count=len(predictions) if solved else (64 if sequential else 32)
    if solved and not np.array_equal(rows,predictions):
        raise ValueError("Solved joint reference changed")
    if rows.shape!=(expected_count,16) or spans.shape!=(expected_count,) or not np.isfinite(rows).all() or not np.isfinite(spans).all() or np.any(spans<=0) or spans.sum()>3600:
        raise ValueError('Invalid continuous waypoint clock')
    if not np.array_equal(rows[[0,-1]],predictions[[0,-1]]) or not np.array_equal(rows[:,GRIP_SLOTS],predictions[:,GRIP_SLOTS]):
        raise ValueError('Continuous smoothing changed endpoints or grippers')
    if np.abs(rows[:,ARM_SLOTS]-predictions[:,ARM_SLOTS]).max()>math.radians(2)+1e-12:
        raise ValueError('Continuous smoothing exceeds two-degree bound')
    if np.any(rows[:,ARM_SLOTS]<model.limits[:,0]) or np.any(rows[:,ARM_SLOTS]>model.limits[:,1]):
        raise ValueError('Smoothed waypoints exceed joint bounds')
    for raw,adjusted in zip(predictions,rows):
        if np.linalg.norm(np.asarray(model.tips(raw[ARM_SLOTS]))-np.asarray(model.tips(adjusted[ARM_SLOTS])),axis=1).max()>.005+1e-12:
            raise ValueError('Continuous smoothing exceeds five-millimetre bound')
    weight=metadata.get('smoothing_weight')
    if type(weight) not in (float,int) or not math.isfinite(weight) or not 0<=weight<=.01:
        raise ValueError('Invalid continuous smoothing weight')
    splice=action.get('splice');offset=metadata.get('offset_seconds');blend=metadata.get('blend_seconds')
    if type(offset) not in (float,int) or not math.isfinite(offset) or not 0<=offset<30 or type(blend) not in (float,int) or not math.isfinite(blend):
        raise ValueError('Invalid continuous join timing')
    # Independently bind a partial approach to the same committed posture used
    # by Cartesian verification. Its repeated target has no exposure-time phase.
    from tip_height import RETARGET_POLICY
    repair=plan.get('surface_repair',{})
    partial=repair.get('approach_scale') is not None and repair.get('policy')==RETARGET_POLICY
    handoff_approach=partial and splice is not None
    expected_origin='handoff_approach' if handoff_approach else 'observation'
    if metadata.get('reference_origin','observation')!=expected_origin:
        raise ValueError('Continuous reference origin mismatch')
    reference_source=np.asarray(splice['q']) if handoff_approach else source
    elapsed=splice.get('elapsed') if splice is not None else 0.
    if type(elapsed) not in (int,float) or not math.isfinite(elapsed) or not 0<=elapsed<30:
        raise ValueError('Invalid observation-to-handoff age')
    expected_offset=0. if handoff_approach else elapsed
    if splice is None:
        if offset!=0 or blend!=0 or metadata.get('parent_plan_id')!='' or plan.get('start_at') is not None:
            raise ValueError('Unexpected continuous parent binding')
    else:
        import uuid
        uuid.UUID(splice['parent_plan_id'])
        if metadata.get('parent_plan_id')!=splice['parent_plan_id'] or offset!=expected_offset or blend<1 or blend+1>=plan['duration'] or plan.get('start_at')!=splice['start_at']:
            raise ValueError('Continuous parent or handoff mismatch')
    budget=action['observation_budget'];delay=splice['handoff_delay'] if splice else 0.
    if type(delay) not in (int,float) or not math.isfinite(delay) or not 0<=delay<=24 or not 2<=plan['duration']<=min(24.,29.-budget['age_seconds']-delay)+1e-9:
        raise ValueError('Continuous prefix exceeds fresh execution window')
    if splice is not None:
        count=math.ceil(blend*120)
        nominal=_reference(reference_source,rows,spans)(offset+np.linspace(0.,blend,count+1))[0]
        values=np.vstack((np.asarray(splice['q']),nominal))[:,GRIP_SLOTS]
        changes=np.diff(values,axis=0)
        if np.any(np.any(changes>1e-7,axis=0)&np.any(changes< -1e-7,axis=0)):
            raise ValueError('Continuous join would skip a gripper reversal')
    if sequential:
        from sequential_cycle import endpoint_hold,ENDPOINT_HOLD_SECONDS
        expected=reconstruct(reference_source,rows,spans,offset,blend,splice,endpoint_hold(plan))
        count=round(ENDPOINT_HOLD_SECONDS*120)
        expected=tuple(np.vstack((values,np.repeat(values[-1:],count,axis=0) if i==0
                         else np.zeros((count,16)))) for i,values in enumerate(expected))
    else:
        expected=reconstruct(reference_source,rows,spans,offset,blend,splice,plan['duration'])
    for key,wanted in zip(('path16','velocity16','acceleration16'),expected):
        actual=np.asarray(plan.get(key))
        if actual.shape!=wanted.shape or not np.allclose(actual,wanted,atol=1e-9,rtol=0.):
            raise ValueError('Continuous polynomial or stopping samples mismatch')
    if np.abs(expected[1][-1]).max()>1e-10 or np.abs(expected[2][-1]).max()>1e-10:
        raise ValueError('Continuous prefix must retain a complete stop')
    return expected[0][-1]
