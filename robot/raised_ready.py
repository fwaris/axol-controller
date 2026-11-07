"""Independent acceptance of one explicitly reviewed upward Table ready route."""
import numpy as np
from tip_height import height_floor, MARGIN, gripper_lows, elbow_lows
from preparation_kinematics import transforms, all_tips

POLICY = "raised_ready_v1"
PROFILE = "preparation_default_table_splayed"

def heights(model, frames):
    hands = gripper_lows(model, frames)
    return np.column_stack((
        *(np.min(np.stack([v for name,v in hands if name.startswith(side+"_")]), axis=0) for side in ("left","right")),
        *(v for _,v in elbow_lows(model, frames))))

def entry(model, q, source):
    tabletop = height_floor(source)
    if tabletop is None:
        raise ValueError("Set the tabletop height before raised ready recovery")
    initial = heights(model, transforms(model, np.asarray(q)[None,:]))[0]
    floor = tabletop + MARGIN
    if initial[:2].min() < tabletop + .002:
        raise ValueError("Raised ready recovery requires both grippers at least 2 mm above the tabletop")
    if initial[2:].min() < floor - .04:
        raise ValueError("Raised ready recovery elbow is more than 40 mm below the normal floor")
    return initial, floor

def validate(model, path, action, plan):
    from preparation_geometry import scene_default_pose_target
    rows = np.asarray(path,dtype=float)
    if (action.get("kind")!=PROFILE or action.get("raised_ready_policy")!=POLICY
            or action.get("operator_direct") is not True
            or action.get("table_ready_goal_height") != height_floor(action)
            or plan.get("raised_ready_policy")!=POLICY
            or plan.get("preparation_preview",{}).get("raised_ready_policy")!=POLICY
            or rows.ndim!=2 or rows.shape[1]!=14 or not 2<=len(rows)<=7201):
        raise ValueError("Matching bounded raised Table ready support required")
    expected = scene_default_pose_target(PROFILE,model,action)
    if not np.allclose(rows[-1],expected,atol=1e-10,rtol=0):
        raise ValueError("Raised ready calibrated target changed")
    initial,floor = entry(model,rows[0],action)
    affected=initial<floor
    lower=np.where(affected,initial-.000001,floor)
    values=heights(model,transforms(model,rows))
    if np.any(values<lower-1e-9) or np.any(np.diff(values[:,affected],axis=0)<-1e-7):
        raise ValueError("Raised ready surfaces must rise without lowering their starting bounds")
    if values[-1].min()<floor+.008-1e-9:
        raise ValueError("Raised ready endpoint lacks normal settling clearance")
    velocity=np.diff(rows,axis=0)*120
    acceleration=np.diff(np.vstack((np.zeros(14),velocity,np.zeros(14))),axis=0)*120
    if np.abs(velocity).max()>.05+1e-5 or np.abs(acceleration).max()>.05+1e-4:
        raise ValueError("Raised ready exceeds slow recovery dynamics")
    if np.linalg.norm(np.diff(all_tips(model,rows),axis=0),axis=2).max()*120>.01+1e-5:
        raise ValueError("Raised ready exceeds slow hand speed")
    radius=.5+sum(np.linalg.norm(origin[:3,3]) for _,_,origin,_,_ in model.joints)
    def interval(a,ha,b,hb,depth):
        if np.all(np.minimum(ha,hb)-radius*np.abs(a-b).sum()*.5>=lower):return
        if depth>=16:raise ValueError("Cannot certify raised ready interpolation")
        middle=(a+b)*.5
        hm=heights(model,transforms(model,middle[None,:]))[0]
        if np.any(hm<lower-1e-9):raise ValueError("Raised ready interpolation lowers a surface")
        interval(a,ha,middle,hm,depth+1);interval(middle,hm,b,hb,depth+1)
    for a,ha,b,hb in zip(rows[:-1],values[:-1],rows[1:],values[1:]):
        interval(a,ha,b,hb,0)

def check_live(controller,plan,target):
    binding=plan.get("preparation_binding",{})
    if (plan.get("raised_ready_policy")!=POLICY or binding.get("operator_token")!=controller.operator.token
            or controller.operator.mode!="arms" or binding.get("arm_generation")!=controller.state.generation
            or binding.get("arm_epoch")!=controller.state.epoch or plan.get("model_id")!=controller.backend.model.id):
        raise ValueError("Raised ready authority changed")
    model=controller.backend.model
    initial,floor=entry(model,plan["start"],plan)
    values=heights(model,transforms(model,np.asarray([controller.state.measured,target])))
    strict=np.asarray(plan.get("_raised_ready_strict",initial>=floor))
    strict |= values.min(axis=0)>=floor+.001
    plan["_raised_ready_strict"]=strict.tolist()
    lower=np.where(strict,floor,initial-.00025)
    lower[:2]=np.maximum(lower[:2],height_floor(plan)+.002)
    violations = np.argwhere(values < lower - 1e-9)
    if len(violations):
        row, part = violations[0]
        name = ("left_gripper", "right_gripper", "left_elbow", "right_elbow")[part]
        raise ValueError(f"Raised ready {name} is {values[row,part]:.4f} m; requires {lower[part]:.4f} m; hold retained")

def complete(model,measured,plan):
    return bool(heights(model,transforms(model,np.asarray([measured]))).min()>=height_floor(plan)+MARGIN+.001)

