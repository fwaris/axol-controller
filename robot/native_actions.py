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
    if message.get("supervised") is not True:
        raise ValueError("Model-led tasks require explicit operator supervision")
    table=message.get("workspace")
    return mode, None if table is None else workspace(table)
