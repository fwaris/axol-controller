"""Native channel layout and table/input validation shared by acceptance/execution."""
import math
import numpy as np
from arm_model import vector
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

TASK_EXECUTION_POLICY = "bounded_prefix_v1"
TASK_OBSERVATION_TIMEOUT = 30.
TASK_OBSERVATION_RESERVE = 1.
GRIPPER_TARGET_POLICY = "unit_interval_v1"
JOINT_TARGET_POLICY = "range_margin_10pct_v1"


def policy_commands(value):
    """Decode every original channel; project grippers without changing joints."""
    if not isinstance(value,list) or len(value)!=16 or any(type(x) not in (int,float) for x in value):
        raise ValueError("Policy targets must contain sixteen finite numbers")
    q=vector(value,16).copy()
    q[GRIP_SLOTS]=np.clip(q[GRIP_SLOTS],0.,1.)
    return q


def projected_task_target(model,value):
    """Correct only model angles within 10% of each joint's full range."""
    q=policy_commands(value)
    joints=q[ARM_SLOTS]
    lower,upper=model.limits[:,0],model.limits[:,1]
    margin=.1*(upper-lower)
    excess=np.maximum(0.,np.maximum(lower-joints,joints-upper))
    if np.any(excess>margin+1e-12):
        index=int(np.flatnonzero(excess>margin+1e-12)[0])
        raise ValueError(f'Predicted arm joint {index} exceeds the 10% range correction allowance')
    q[ARM_SLOTS]=np.clip(joints,lower,upper)
    return validate_native(model,q.tolist())


def policy_target(model, value):
    """Strict complete-target validation, including legacy policy requests."""
    return validate_native(model,policy_commands(value).tolist())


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


def task_workspace(message, kind):
    """Bind optional task geometry; missing mode retains strict legacy behavior.

    Known geometry is retained for the unchanged preparation handoff. Model-led
    task trajectories make no claim of independent table collision validation.
    """
    mode=message.get("table_mode", "measured")
    if mode=="measured":return mode, workspace(message.get("workspace"))
    if mode!="model_led" or kind not in ("task_begin", "task_policy"):
        raise ValueError("Unsupported table mode for this motion")
    direct=message.get('operator_direct') is True
    if direct:
        import uuid
        uuid.UUID(message.get('operator_token',''))
    if message.get("supervised") is not True and not direct:
        raise ValueError("Model-led tasks require an explicit operator intent")
    table=message.get("workspace")
    return mode, None if table is None else workspace(table)
