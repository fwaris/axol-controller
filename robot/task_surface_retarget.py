"""Independent Cartesian acceptance for elbows-up task repairs; no IK or drivers."""
import math
import numpy as np
from preparation_kinematics import transforms
from tip_height import MARGIN, RETARGET_POLICY, gripper_lows, elbow_lows, check_rows, references

SLOTS = [0,1,2,3,4,5,6,8,9,10,11,12,13,14]
GRIPS = [7,15]
MAXIMUM_LIFT = .200
PATH_RESERVE = .005
RESERVE = PATH_RESERVE + .002


def verify(model, predictions, plan, minimum, action):
    repair = plan["surface_repair"]
    if (not isinstance(action,dict) or action.get("surface_retarget_policy") != RETARGET_POLICY
            or repair.get("policy") != RETARGET_POLICY or repair.get("maximum_lift") != MAXIMUM_LIFT
            or repair.get("trajectory_reserve") != PATH_RESERVE
            or action.get("kind") != "task_policy" or action.get("operator_direct") is not True):
        raise ValueError("Matching explicit elbows-up task repair required")
    rows = np.asarray(repair.get("rows"),dtype=float)
    count = repair.get("accepted_steps")
    if rows.shape != (32,16) or not np.isfinite(rows).all() or type(count) is not int or not 1<=count<=32:
        raise ValueError("Invalid elbows-up repaired chunk")
    if np.any(rows[:,SLOTS]<model.limits[:,0]) or np.any(rows[:,SLOTS]>model.limits[:,1]):
        raise ValueError("Elbows-up repair exceeds native joint limits")
    hand_lifts=np.asarray(repair.get("hand_lifts"),dtype=float)
    if hand_lifts.shape!=(32,2) or not np.isfinite(hand_lifts).all() or np.any(hand_lifts<0) or np.any(hand_lifts>MAXIMUM_LIFT):
        raise ValueError("Invalid coordinated hand lift bounds")
    if count<32 and not np.array_equal(hand_lifts[count:],np.broadcast_to(hand_lifts[count-1],(32-count,2))):
        raise ValueError("Coordinated hand lifts changed the discarded tail")
    fraction = repair.get("approach_scale")
    if fraction is not None:
        if type(fraction) not in (int,float) or fraction not in (.75,.5,.25,.125,.0625,.03125,.015625) or count!=1:
            raise ValueError("Invalid elbows-up approach fraction")
        anchor = np.asarray(action.get("splice",{}).get("q",action["state"]),dtype=float)
        if anchor.shape!=(16,) or not np.isfinite(anchor).all():
            raise ValueError("Invalid elbows-up approach anchor")
        lifts = np.asarray(repair.get("approach_lifts"),dtype=float)
        if lifts.shape!=(2,) or not np.isfinite(lifts).all() or np.any(lifts<0) or np.any(lifts>MAXIMUM_LIFT):
            raise ValueError("Elbows-up approach exceeds 200 mm")
        if not np.array_equal(rows,np.broadcast_to(rows[0],rows.shape)) or not np.array_equal(rows[0,GRIPS],anchor[GRIPS]):
            raise ValueError("Partial elbows-up approach must hold the committed jaws")
        before = transforms(model,predictions[:1,SLOTS])
        initial = transforms(model,anchor[None,SLOTS])
        after = transforms(model,rows[:1,SLOTS])
        for index,side in enumerate(("left","right")):
            name=side+"_gripper"
            target=before[name][0].copy()
            origin=initial[name][0]
            target[:3,3]=origin[:3,3]+fraction*(target[:3,3]-origin[:3,3])
            qa,qb=_quaternion(origin[:3,:3]),_quaternion(target[:3,:3])
            if np.dot(qa,qb)<0:qb=-qb
            quaternion=(1-fraction)*qa+fraction*qb
            target[:3,:3]=_rotation(quaternion/np.linalg.norm(quaternion))
            # Project the actual partial Cartesian target, not its unexecuted endpoint.
            required=_minimum_lift(model,side,target,minimum)
            if lifts[index]<required-1e-8 or not np.all(hand_lifts[:,index]==lifts[index]):
                raise ValueError("Partial hand retargeting has inconsistent coordinated lift")
            target[2,3]+=lifts[index]
            _pose_check(after[name][0],target)
    else:
        if repair.get("approach_lifts") is not None:
            raise ValueError("Unexpected elbows-up approach lifts")
        if not np.array_equal(rows[:count,GRIPS],predictions[:count,GRIPS]):
            raise ValueError("Elbows-up repair changed jaw order")
        if count<32 and not np.array_equal(rows[count:],np.broadcast_to(rows[count-1],(32-count,16))):
            raise ValueError("Elbows-up repair changed the discarded tail")
        before=transforms(model,predictions[:count,SLOTS])
        after=transforms(model,rows[:count,SLOTS])
        for index,side in enumerate(("left","right")):
            name=side+"_gripper"
            for step,(original,repaired) in enumerate(zip(before[name],after[name])):
                delta=repaired[:3,3]-original[:3,3]
                if np.linalg.norm(delta[:2])>.001+1e-9 or not -1e-9<=delta[2]<=MAXIMUM_LIFT+1e-9:
                    raise ValueError("Elbows-up repair exceeds its Cartesian bounds")
                target=original.copy()
                required=_minimum_lift(model,side,original,minimum)
                lift=hand_lifts[step,index]
                if lift<required-1e-8 or abs(delta[2]-lift)>.001+1e-9:
                    raise ValueError("Hand retargeting has inconsistent coordinated lift")
                target[2,3]+=lift
                _pose_check(repaired,target)
    frame=transforms(model,rows[:,SLOTS])
    if any(float(h.min())<minimum+MARGIN+RESERVE-1e-8 for _,h in elbow_lows(model,frame)):
        raise ValueError("Elbows-up repair lacks elbow settling clearance")
    check_rows(model,rows[:,SLOTS],minimum+RESERVE-.0002)
    return rows


def check_task_path(model, rows, minimum, action, plan):
    """Independent complete-path reserve, including joins and stopped prefixes."""
    from tip_height import check_path
    repair = plan.get('surface_repair')
    if (action.get('surface_retarget_policy') != RETARGET_POLICY
            or not isinstance(repair, dict) or repair.get('policy') != RETARGET_POLICY
            or repair.get('trajectory_reserve') != PATH_RESERVE):
        raise ValueError('Matching task execution clearance reserve required')
    try:
        check_path(model, rows, minimum + PATH_RESERVE)
    except ValueError as error:
        raise ValueError(f'Task planning clearance needs {minimum + .010 + PATH_RESERVE:.4f} m '
                         f'({minimum + .010:.4f} m live limit + 5 mm execution reserve): {error}') from error


def _minimum_lift(model,side,frame,minimum):
    low=min(float(np.min(frame[2,:3] @ points.T+frame[2,3]))
            for _,link,points in references(model.id) if link==side+"_gripper")
    return max(0.,minimum+MARGIN+RESERVE-low)

def _pose_check(actual,target):
    cosine=(np.sum(actual[:3,:3]*target[:3,:3])-1)*.5
    if np.linalg.norm(actual[:3,3]-target[:3,3])>.001+1e-9 or math.acos(float(np.clip(cosine,-1,1)))>math.pi/180+1e-9:
        raise ValueError("Elbows-up repair changed hand position or orientation")


def _quaternion(r):
    # Largest eigenvector of the symmetric rotation-to-quaternion matrix, xyzw.
    k=np.array([[r[0,0]-r[1,1]-r[2,2],r[0,1]+r[1,0],r[0,2]+r[2,0],r[2,1]-r[1,2]],
                [r[0,1]+r[1,0],r[1,1]-r[0,0]-r[2,2],r[1,2]+r[2,1],r[0,2]-r[2,0]],
                [r[0,2]+r[2,0],r[1,2]+r[2,1],r[2,2]-r[0,0]-r[1,1],r[1,0]-r[0,1]],
                [r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1],r.trace()]])
    return np.linalg.eigh(k)[1][:,-1]


def _rotation(q):
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
