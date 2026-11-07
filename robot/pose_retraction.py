"""Independent lift-first Table ready validation. No route generation or motor imports."""
import numpy as np
from tip_height import height_floor,check_path
from preparation_geometry import TABLE_PROFILES
from surface_recovery import _entry,_validate_path,_check_live,_complete
POLICY='lift_first_v1'
ENTRY_MARGIN=-.005
VERSION=1


def source(value):
    return dict(value,surface_recovery_policy=POLICY)


def entry(model,q,message):
    if message.get('pose_retraction_policy')!=POLICY:raise ValueError('Matching lift-first Table ready support required')
    return _entry(model,q,source(message),POLICY,ENTRY_MARGIN)


def validate(model,path,action,plan):
    meta=plan.get('pose_retraction')
    count=meta.get('prefix_samples') if isinstance(meta,dict) else None
    if (not isinstance(meta,dict) or action.get('kind') not in TABLE_PROFILES or action.get('pose_retraction_policy')!=POLICY
        or type(meta.get('version')) is not int or meta['version']!=VERSION or meta.get('policy')!=POLICY
        or type(count) is not int or not 2<=count<min(len(path),1202)
        or meta.get('prefix_duration')!=(count-1)/120.
        or plan.get('preparation_preview',{}).get('pose_retraction')!=meta
        or plan.get('preparation_preview',{}).get('stages',[None])[0]!=meta['prefix_duration']):
        raise ValueError('Invalid lift-first Table ready plan/timing binding')
    _validate_path(model,path[:count],source(action),POLICY,ENTRY_MARGIN,.030)
    check_path(model,path[count-1:],height_floor(action))


def check_live(controller,plan,target):
    check_plan=dict(plan,surface_recovery_policy=POLICY)
    _check_live(controller,check_plan,target,POLICY,ENTRY_MARGIN)
    if check_plan.get('_recovery_strict'):plan['_recovery_strict']=True


def complete(model,measured,plan):
    return _complete(model,measured,source(plan),POLICY,ENTRY_MARGIN)
