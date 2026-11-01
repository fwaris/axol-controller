"""Runtime sampling, dynamics checks and on-path braking; no route generation."""
import numpy as np
from arm_model import RATE,MAX_VEL,MAX_ACCEL
from native_actions import ARM_SLOTS,GRIP_SLOTS
STOP_TIME = 1.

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
