"""Pure policy segment validation. No hardware or inference imports."""
import hashlib
import json
import math
import uuid
import numpy as np
from arm_planner import RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED, vector

ARM_SLOTS = [*range(7), *range(8, 15)]
GRIP_SLOTS = [7, 15]
LINKS = [f"{side}_{joint}" for side in ("left", "right")
         for joint in ("s2", "s3", "e1", "e2", "w0", "w1", "w2", "gripper")]

def native(arms, grippers):
    return np.r_[arms[:7], grippers[0], arms[7:], grippers[1]]

def validate_native(model, value):
    if not isinstance(value,list) or len(value)!=16 or any(type(x) not in (int,float) for x in value):
        raise ValueError("Native targets must contain sixteen numbers")
    q = vector(value, 16)
    model.validate(q[ARM_SLOTS])
    if np.any(q[GRIP_SLOTS] < 0) or np.any(q[GRIP_SLOTS] > 1):
        raise ValueError("Grippers must use 0 closed / 1 open")
    return q

def workspace(value):
    keys = ("height", "near", "far", "right", "left")
    if not isinstance(value, dict) or set(value) != set(keys):
        raise ValueError("Measured table height and footprint are required")
    if any(type(value[k]) not in (int, float) or not math.isfinite(value[k]) for k in keys):
        raise ValueError("Finite measured workspace values required")
    if not (-1 < value["height"] < 2 and -.5 <= value["near"] < value["far"] <= 2
            and -2 <= value["right"] < value["left"] <= 2):
        raise ValueError("Invalid measured table footprint")
    return dict(value)

def check_table(model, q, table):
    frames = model.transforms(q)
    for side in ("left", "right"):
        points = [frames[f"{side}_{j}"][:3, 3] for j in ("s2","s3","e1","e2","w0","w1","w2","gripper")]
        points.append(np.asarray(model.tips(q)[0 if side == "left" else 1]))
        for a, b in zip(points, points[1:]):
            for p in np.linspace(a, b, 12):
                if (table["near"]-.035 <= p[0] <= table["far"]+.035
                    and table["right"]-.035 <= p[1] <= table["left"]+.035
                    and p[2] <= table["height"]+.035):
                    raise ValueError("Arm/table clearance below 35 mm; reposition and measure the workspace")

def make_plan(model, request, simulate=False):
    action = request["action"]
    if not isinstance(action.get("task"),str) or not 1<=len(action["task"].strip())<=1000:
        raise ValueError("A bounded nonempty task is required")
    start = validate_native(model, action["state"])
    if np.max(np.abs(start[ARM_SLOTS]-vector(request["start"],14))) > math.radians(.5):
        raise ValueError("Measured pose changed after policy observation")
    rows=action["actions"]
    if not isinstance(rows,list) or len(rows)!=32:
        raise ValueError("Policy must return exactly 32 x 16 finite native targets")
    for row in rows: validate_native(model,row)
    predictions = np.asarray(rows, dtype=float)
    if predictions.shape != (32,16) or not np.isfinite(predictions).all():
        raise ValueError("Policy must return exactly 32 x 16 finite native targets")
    for row in predictions:
        validate_native(model, row.tolist())
    table = workspace(action["workspace"])
    # Single-arm commissioning: reject, never silently discard, other-arm commands.
    if np.max(np.abs(predictions[:,8:15]-start[8:15])) > 1e-4 or np.max(np.abs(predictions[:,15]-start[15])) > .001:
        raise ValueError("First trial requires the right arm/gripper to stay parked")
    # Execute a geometric prefix of the first changing policy edge; shared quintic
    # timing starts/ends at rest. Never splice an arbitrary moving trajectory.
    desired = next((row for row in predictions if np.max(np.abs(row-start)) > 1e-6), start)
    delta = desired-start
    if np.max(np.abs(delta))<1e-6: raise ValueError("Policy predicted no movement; inspect the task and observation")
    duration = .5
    bound = min(MAX_VEL*duration/1.875, MAX_ACCEL*duration**2/5.774)
    scale = min(1., bound / max(np.abs(delta[ARM_SLOTS]).max(),1e-12),
                (.2*duration/1.875)/max(np.abs(delta[GRIP_SLOTS]).max(),1e-12))
    for _ in range(12):
        t = np.linspace(0,1,int(duration*RATE)+1)
        blend = 10*t**3-15*t**4+6*t**5
        path16 = start + blend[:,None]*delta*scale
        path = path16[:,ARM_SLOTS]
        tips = np.asarray([model.tips(q) for q in path])
        tip_speed = np.linalg.norm(np.diff(tips,axis=0),axis=2).max(initial=0)*RATE
        if tip_speed <= MAX_TIP_SPEED: break
        scale *= .9*MAX_TIP_SPEED/tip_speed
    else: raise ValueError("Policy prefix cannot meet tip-speed limits")
    vel=np.diff(path,axis=0)*RATE
    acc=np.diff(np.vstack((np.zeros((1,14)),vel,np.zeros((1,14)))),axis=0)*RATE
    if np.abs(vel).max(initial=0)>MAX_VEL+1e-6 or np.abs(acc).max(initial=0)>MAX_ACCEL+1e-6:
        raise ValueError("Policy segment failed independent speed/acceleration checks")
    links=[]
    for q in path:
        model.validate(q)
        model.cross_arm_clearance(q)
        check_table(model,q,table)
        frames=model.transforms(q)
        links.append([frames[name][:3,3].tolist() for name in LINKS[:8]] + [model.tips(q)[0].tolist()] + [frames[name][:3,3].tolist() for name in LINKS[8:]] + [model.tips(q)[1].tolist()])
    identity = json.dumps({"state":start.tolist(),"path":path16.tolist(),
        "model_id":model.id,"observation_id":action["observation_id"],
        "task":action["task"],"workspace":table},sort_keys=True,allow_nan=False,separators=(",",":"))
    digest=hashlib.sha256(identity.encode()).hexdigest()
    return {"planner":"sdk","policy":True,"model_id":model.id,"start":path[0].tolist(),
        "target":path[-1].tolist(),"duration":duration,"rate":RATE,"path":path.tolist(),
        "path16":path16.tolist(),"native_names":[*model.names[:7],"left_gripper",*model.names[7:],"right_gripper"],"native_start":start.tolist(),"native_target":path16[-1].tolist(),
        "tip_start":tips[0].tolist(),"tip_target":tips[-1].tolist(),"links":links,
        "workspace":table,"digest":digest,"observation_id":action["observation_id"],
        "task":action["task"],"previewed":False,"prefix_scale":float(scale),"rest_contact_threshold":6.,
        "description":"Validated 0.5-second geometric prefix; not the complete model horizon"}
