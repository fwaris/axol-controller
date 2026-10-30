"""Task trajectories. Pure numerical work; no motor or network imports.

All edges are quintic Hermite curves, including replacement joins. The path
reserves half the speed/acceleration budget for a one-second time-warp stop.
"""
import hashlib
import json
import math
import numpy as np
from arm_planner import RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED, vector
from policy_trial import ARM_SLOTS, GRIP_SLOTS, LINKS, native, validate_native, workspace, check_table

MAX_DURATION = 24.
STOP_TIME = 1.

def quintic(q0, v0, a0, q1, v1, a1, duration, times):
    t = np.asarray(times)[:, None] / duration
    c0, c1, c2 = q0, v0 * duration, a0 * duration**2 / 2
    d, v, a = q1-c0-c1-c2, v1*duration-c1-2*c2, a1*duration**2-2*c2
    c3, c4, c5 = 10*d-4*v+a/2, -15*d+7*v-a, 6*d-3*v+a/2
    q = c0+t*(c1+t*(c2+t*(c3+t*(c4+t*c5))))
    vel = (c1+t*(2*c2+t*(3*c3+t*(4*c4+t*5*c5))))/duration
    acc = (2*c2+t*(6*c3+t*(12*c4+t*20*c5)))/duration**2
    return q, vel, acc

def curve(rows, duration):
    rows = np.asarray(rows)
    dt = duration/(len(rows)-1)
    velocities = np.zeros_like(rows)
    velocities[1:-1] = (rows[2:]-rows[:-2])/(2*dt)
    # Suppress overshoot at reversals and plateaus.
    left, right = rows[1:-1]-rows[:-2], rows[2:]-rows[1:-1]
    velocities[1:-1][left*right <= 0] = 0
    result = [[], [], []]
    count = int(round(duration*RATE))
    for i in range(count+1):
        time = i/RATE
        edge = min(int(time/dt),len(rows)-2)
        values = quintic(rows[edge],velocities[edge],np.zeros(16),
                         rows[edge+1],velocities[edge+1],np.zeros(16),dt,[time-edge*dt])
        for target, value in zip(result,values): target.append(value[0])
    return tuple(np.asarray(x) for x in result)

def sample(plan, time):
    index = min(max(0.,time*RATE),len(plan["path16"])-1)
    lo = int(index); hi = min(lo+1,len(plan["path16"])-1); fraction=index-lo
    return tuple(np.asarray(plan[key][lo])*(1-fraction)+np.asarray(plan[key][hi])*fraction
                 for key in ("path16","velocity16","acceleration16"))

def check_dynamics(q, vel, acc, reserve=True):
    factor = .5 if reserve else 1.
    if not all(np.isfinite(x).all() for x in (q,vel,acc)):
        raise ValueError("Non-finite task trajectory")
    if np.max(np.abs(vel[:,ARM_SLOTS])) > MAX_VEL*factor+1e-6:
        raise ValueError("Task velocity exceeds reserved limit")
    if np.max(np.abs(acc[:,ARM_SLOTS])) > MAX_ACCEL*factor+1e-6:
        raise ValueError("Task acceleration exceeds reserved limit")
    if np.max(np.abs(vel[:,GRIP_SLOTS])) > .2*factor+1e-6:
        raise ValueError("Task gripper speed exceeds limit")
    if np.max(np.abs(acc[:,GRIP_SLOTS])) > .4*factor+1e-6:
        raise ValueError("Task gripper acceleration exceeds limit")
    # Independent sampled differences catch incorrect polynomial derivatives.
    dv=np.diff(q,axis=0)*RATE
    da=np.diff(dv,axis=0)*RATE
    if np.abs(dv[:,ARM_SLOTS]).max(initial=0)>MAX_VEL*factor+1e-5 or np.abs(da[:,ARM_SLOTS]).max(initial=0)>MAX_ACCEL*factor+1e-4:
        raise ValueError("Sampled task dynamics failed")

def make_plan(model, request, simulate=False):
    action=request["action"]
    table=workspace(action["workspace"])
    start=validate_native(model,action["state"])
    returning=action["kind"]=="task_return"
    if returning:
        goal=vector(action["target"],14)
        model.validate(goal)
        rows=np.vstack((start,native(goal,start[GRIP_SLOTS])))
        duration=max(2.,np.max(np.abs(goal-start[ARM_SLOTS]))*1.875/(MAX_VEL*.45),
                     math.sqrt(np.max(np.abs(goal-start[ARM_SLOTS]))*6/(MAX_ACCEL*.45)))
    else:
        raw=action["actions"]
        if not isinstance(raw,list) or len(raw)!=32:
            raise ValueError("Expected 32 native predictions")
        predictions=np.asarray([validate_native(model,row) for row in raw])
        if np.max(np.abs(predictions[:,8:15]-start[8:15]))>1e-4 or np.max(np.abs(predictions[:,15]-start[15]))>.001:
            raise ValueError("Policy requires the right arm and gripper to remain parked")
        if np.max(np.abs(predictions-start))<1e-6:
            raise ValueError("Policy predicted no movement; inspect the task")
        rows=np.vstack((start,predictions))
        budget=float(action.get("latency_budget",6.))
        if not math.isfinite(budget) or not .1<=budget<=12:
            raise ValueError("Invalid measured pipeline latency")
        duration=max(4.,2*budget+STOP_TIME+1.)
    duration=math.ceil(duration*RATE)/RATE
    while duration<=MAX_DURATION:
        q,vel,acc=curve(rows,duration)
        try:
            check_dynamics(q,vel,acc)
            candidate_tips=np.asarray([model.tips(row[ARM_SLOTS]) for row in q])
            if np.linalg.norm(np.diff(candidate_tips,axis=0),axis=2).max(initial=0)*RATE>MAX_TIP_SPEED*.5+1e-6:
                raise ValueError("Task tip speed requires slower timing")
            break
        except ValueError:
            duration=math.ceil(duration*1.2*RATE)/RATE
    else: raise ValueError("Prediction cannot fit the bounded slow-motion horizon")
    splice=action.get("splice")
    start_at=None
    if splice:
        elapsed=float(splice["elapsed"])
        blend=float(splice["blend"])
        start_at=float(splice["start_at"])
        if not 0<=elapsed<duration or blend<STOP_TIME or elapsed+blend>=duration-STOP_TIME:
            raise ValueError("Prediction arrived too late for a continuous join")
        end_index=int(round((elapsed+blend)*RATE))
        first_index=int(round(elapsed*RATE))
        old=[vector(splice[key],16) for key in ("q","v","a")]
        times=np.arange(int(round(blend*RATE))+1)/RATE
        join=quintic(*old,q[end_index],vel[end_index],acc[end_index],blend,times)
        q,vel,acc=tuple(np.vstack((value[:-1],tail[end_index:])) for value,tail in zip(join,(q,vel,acc)))
        check_dynamics(q,vel,acc)
        duration=(len(q)-1)/RATE
    tips=[]; links=[]
    for index,row in enumerate(q):
        model.validate(row[ARM_SLOTS])
        if np.any(row[GRIP_SLOTS]<0) or np.any(row[GRIP_SLOTS]>1):
            raise ValueError("Gripper interpolation exceeds native limits")
        model.cross_arm_clearance(row[ARM_SLOTS])
        check_table(model,row[ARM_SLOTS],table)
        tip=model.tips(row[ARM_SLOTS]);tips.append(tip)
        if index%12==0 or index==len(q)-1:
            frames=model.transforms(row[ARM_SLOTS])
            links.append([frames[name][:3,3].tolist() for name in LINKS[:8]]+[tip[0].tolist()]
                         +[frames[name][:3,3].tolist() for name in LINKS[8:]]+[tip[1].tolist()])
    tips=np.asarray(tips)
    if np.linalg.norm(np.diff(tips,axis=0),axis=2).max(initial=0)*RATE>MAX_TIP_SPEED*.5+1e-6:
        raise ValueError("Task tip speed exceeds reserved stopping limit")
    digest=hashlib.sha256(json.dumps({"q":q.tolist(),"model":model.id,"run":action["run_id"],
        "workspace":table,"start_at":start_at},sort_keys=True,allow_nan=False).encode()).hexdigest()
    return dict(task=True,policy=False,planner="sdk",model_id=model.id,run_id=action["run_id"],
        start=q[0,ARM_SLOTS].tolist(),target=q[-1,ARM_SLOTS].tolist(),duration=duration,rate=RATE,
        path=q[:,ARM_SLOTS].tolist(),path16=q.tolist(),velocity16=vel.tolist(),acceleration16=acc.tolist(),
        links=links,preview_rate=10,workspace=table,digest=digest,tip_start=tips[0].tolist(),
        tip_target=tips[-1].tolist(),native_start=q[0].tolist(),native_target=q[-1].tolist(),
        start_at=start_at,observation_id=action.get("observation_id"),returning=returning,
        rest_contact_threshold=6.,description="Validated task trajectory; contact is not simulated")

def braking_samples(plan, elapsed):
    """Time warp stays on the validated path and starts with unchanged q/v/a."""
    times=np.arange(int(STOP_TIME*RATE)+1)/RATE
    u=times/STOP_TIME
    offsets=STOP_TIME*(u-u**3+.5*u**4)
    speed=1-3*u**2+2*u**3
    acceleration=(-6*u+6*u**2)/STOP_TIME
    q=[];v=[];a=[]
    for offset,s,d in zip(offsets,speed,acceleration):
        p,pv,pa=sample(plan,elapsed+offset)
        q.append(p);v.append(pv*s);a.append(pa*s*s+pv*d)
    values=tuple(np.asarray(x) for x in (q,v,a))
    check_dynamics(*values,reserve=False)
    return values
