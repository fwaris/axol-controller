"""Observe/move/hold contract and progress evidence. No motor authority."""
import math
from dataclasses import dataclass
import numpy as np
from task_completion import cycle_limits, CYCLE_DEFAULTS, DEFAULT_JOINT_DEGREES, validate_joint_degrees

STRATEGY = 'observe_move_hold_v1'
BUDGET_VERSION = 2
MAX_SECONDS = 8.
MAX_TRAVEL = .030
ENDPOINT_HOLD_VERSION = 2
ENDPOINT_HOLD_SECONDS = 1.5
SETTLED_SECONDS = .20
# Task completion tolerance; the live two-degree tracking stop is unchanged.
SETTLED_JOINT_DEGREES = DEFAULT_JOINT_DEGREES
SETTLED_POSITION_MM = 3.
SETTLED_JAW_ERROR = .01
SETTLED_CLEARANCE_M = .005


def endpoint_hold(plan):
    value=plan.get('endpoint_hold')
    if (not isinstance(value,dict) or type(value.get('version')) is not int
            or value['version']!=ENDPOINT_HOLD_VERSION or value.get('seconds')!=ENDPOINT_HOLD_SECONDS):
        raise ValueError('Matching bounded endpoint hold support required')
    motion=value.get('motion_seconds')
    if (type(motion) not in (int,float) or not math.isfinite(motion) or motion<2.
            or abs(motion+ENDPOINT_HOLD_SECONDS-plan['duration'])>1e-9
            or abs(motion*120-round(motion*120))>1e-8):
        raise ValueError('Endpoint settling must fit inside the eight-second motion budget')
    return motion


def strategy(value):
    selected = value.get('execution_strategy')
    if selected is None:
        return False
    if selected != STRATEGY or value.get('continuity_version') is not None or value.get('splice') is not None:
        raise ValueError('Incompatible observe/move/hold strategy')
    return True


def ordered_rows(source, predictions):
    """Reach each arm target before its jaw command; never skip a jaw edge."""
    rows = []
    previous = np.asarray(source, dtype=float)
    for target in predictions:
        target = np.asarray(target, dtype=float)
        approach = target.copy()
        approach[[7, 15]] = previous[[7, 15]]
        rows.extend((approach, target.copy()))
        previous = target
    return np.asarray(rows)


def validate_bounds(model, plan, *, sampled_tips=None, limits=CYCLE_DEFAULTS):
    if type(plan.get('sequential_cycle_version')) is not int or plan['sequential_cycle_version'] != BUDGET_VERSION:
        raise ValueError('Matching sequential movement budget required')
    if not 0 < plan['duration'] <= limits["cycle_seconds"] + 1e-9:
        raise ValueError("Sequential move exceeds eight seconds including stop" if limits["cycle_seconds"] == 8 else f"Sequential move exceeds {limits['cycle_seconds']} seconds including stop")
    path = np.asarray(plan['path16'])
    boundary=round(endpoint_hold(plan)*120)
    if (len(path)!=round(plan['duration']*120)+1
            or not np.array_equal(path[boundary:],np.broadcast_to(path[-1],path[boundary:].shape))
            or any(np.abs(np.asarray(plan[key])[boundary:]).max()>1e-10
                   for key in ('velocity16','acceleration16'))):
        raise ValueError('Endpoint hold must remain stationary with zero velocity and acceleration')
    # The acceptance caller already computed both tips from the identical arm channels.
    points = (np.asarray([model.tips(np.r_[row[:7], row[8:15]]) for row in path])
              if sampled_tips is None else sampled_tips)
    if points.shape != (len(path), 2, 3) or not np.isfinite(points).all():
        raise ValueError('Invalid sampled hand positions')
    travel = np.linalg.norm(np.diff(points, axis=0), axis=2).sum(axis=0)
    if np.any(travel > limits["travel_mm"]/1000. + 1e-9):
        raise ValueError("Sequential move exceeds thirty millimetres of hand travel" if limits["travel_mm"]==30 else f"Sequential move exceeds {limits['travel_mm']} mm of hand travel")
    if any(np.abs(np.asarray(plan[key])[-1]).max() > 1e-10 for key in ('velocity16', 'acceleration16')):
        raise ValueError('Sequential move lacks a complete validated stop')
    return travel.tolist()



@dataclass(frozen=True)
class EndpointSettling:
    since: float | None = None
    last_feedback: float | None = None
    stable_seconds: float = 0.
    longest_seconds: float = 0.
    last_failure: dict | None = None


def advance_settling(previous, response, feedback_time, hold_started):
    """Count distinct, fresh measured feedback, never repeated control-loop reads."""
    if feedback_time < hold_started or (previous.last_feedback is not None
                                        and feedback_time <= previous.last_feedback):
        return previous
    continuous=(previous.last_feedback is not None
                and feedback_time-previous.last_feedback <= .1+1e-9)
    since=(previous.since if continuous else None) if response['settled'] else None
    if response['settled'] and since is None:
        since=feedback_time
    stable=feedback_time-since if since is not None else 0.
    return EndpointSettling(since,feedback_time,stable,max(previous.longest_seconds,stable),
                            previous.last_failure if response['settled'] else dict(response))


def endpoint_response(model, measured, target, minimum, joint_tolerance=SETTLED_JOINT_DEGREES, *, full_arm=False, position_mm=SETTLED_POSITION_MM, limits=CYCLE_DEFAULTS):
    """Completion evidence, separate from the unchanged two-degree live stop."""
    joint_tolerance=validate_joint_degrees(joint_tolerance)
    measured,target=np.asarray(measured),np.asarray(target)
    error=describe(model,measured,target)
    joint=error['maximum_joint_change_deg']
    position=max(error['displacement_mm'])
    orientation=max(error['rotation_deg'])
    jaw=float(np.max(np.abs(error['jaw_change'])))
    clearance=None
    if minimum is not None:
        from tip_height import arm_surface_lows,lows,MARGIN
        surfaces=arm_surface_lows if full_arm else lows
        values=surfaces(model,model.transforms(measured[np.r_[0:7,8:15]]))
        clearance=min(float(height) for _,height in values)-(minimum+MARGIN)
    return dict(settled=(joint<=joint_tolerance and position<=position_mm
                        and orientation<=joint_tolerance and jaw<=limits["jaw_permille"]/1000.
                        and (clearance is None or clearance>=limits["reserve_mm"]/1000.)),
        joint_error_deg=joint,joint_tolerance_deg=joint_tolerance,position_error_mm=position,position_tolerance_mm=position_mm,orientation_error_deg=orientation,orientation_tolerance_deg=joint_tolerance,
        jaw_error=jaw,jaw_tolerance=limits["jaw_permille"]/1000.,surface_clearance_m=clearance,required_clearance_m=limits["reserve_mm"]/1000.,stable_required_s=limits["stable_ms"]/1000.)


def endpoint_failure_summary(response, joint_tolerance=SETTLED_JOINT_DEGREES):
    """Explain every currently failing completion criterion, or the stable-time requirement."""
    joint_tolerance=validate_joint_degrees(joint_tolerance)
    if not response:
        return 'endpoint feedback unavailable'
    failures=[]
    for key,limit,label,unit in (
        ('joint_error_deg',joint_tolerance,'joint error','deg'),
        ('position_error_mm',response.get('position_tolerance_mm', SETTLED_POSITION_MM),'hand position error','mm'),
        ('orientation_error_deg',joint_tolerance,'hand orientation error','deg'),
        ('jaw_error',response.get('jaw_tolerance', SETTLED_JAW_ERROR),'jaw error','')):
        value=response.get(key)
        if value is None or not math.isfinite(value):
            failures.append(f'{label} unavailable')
        elif value>limit:
            failures.append(f'{label} {value:.3f} {unit} (maximum {limit:.3f} {unit})'.replace('  ', ' '))
    required_clearance = response.get('required_clearance_m',SETTLED_CLEARANCE_M)
    stable_required = response.get('stable_required_s', SETTLED_SECONDS)
    clearance=response.get('surface_clearance_m')
    if clearance is not None and (not math.isfinite(clearance) or clearance<required_clearance):
        failures.append(f'height clearance reserve {clearance*1000:.1f} mm (minimum {required_clearance*1000:.1f} mm)')
    if not failures:
        stable=response.get('stable_seconds')
        if stable is not None:
            message=f'endpoint in tolerance for {stable:.3f} seconds (requires {stable_required:.2f} seconds)'
            previous=response.get('last_unsettled_error')
            if previous:
                message+='; last blocker: '+endpoint_failure_summary(previous,joint_tolerance)
            return message
        return f'endpoint criteria were not continuously satisfied for {stable_required:.2f} seconds'
    return '; '.join(failures)


def describe(model, before, after):
    """Signed tool displacement, rotation vector and jaws, with readable units."""
    before, after = np.asarray(before), np.asarray(after)
    a = model.transforms(np.r_[before[:7], before[8:15]])
    b = model.transforms(np.r_[after[:7], after[8:15]])
    features, travel, rotation = [], [], []
    for side, jaw in (('left', 7), ('right', 15)):
        first, last = a[side + '_gripper'], b[side + '_gripper']
        delta = (last[:3, 3] - first[:3, 3]) * 1000
        matrix = last[:3, :3] @ first[:3, :3].T
        theta = math.acos(np.clip((np.trace(matrix) - 1) / 2, -1, 1))
        vector = np.array([matrix[2, 1]-matrix[1, 2], matrix[0, 2]-matrix[2, 0], matrix[1, 0]-matrix[0, 1]])
        vector *= .5 if theta < 1e-8 else theta / (2 * math.sin(theta))
        degrees = np.degrees(vector)
        features.extend([*delta, *(degrees / .5), (after[jaw]-before[jaw]) / .01])
        travel.append(float(np.linalg.norm(delta)))
        rotation.append(math.degrees(theta))
    return dict(features=features, displacement_mm=travel, rotation_deg=rotation,
                jaw_change=(after[[7, 15]]-before[[7, 15]]).tolist(),
                maximum_joint_change_deg=float(np.degrees(np.abs(after[np.r_[0:7, 8:15]]-before[np.r_[0:7, 8:15]])).max()))


def progress_guards(value):
    expected = {"negligible", "reversing", "rejections"}
    if value is None:
        return dict(version=2, measured_response=True, negligible=True, reversing=True, rejections=True)
    if isinstance(value, dict) and value.get("version") == 2:
        expected.add("measured_response")
    if (not isinstance(value, dict) or set(value) != expected | {"version"}
            or type(value["version"]) is not int or value["version"] not in (1, 2)
            or any(type(value[key]) is not bool for key in expected)):
        raise ValueError("Invalid task progress guard settings")
    return value.copy()


def forecast_progress(model, action, plan):
    context = action.get("preflight_progress")
    limits = cycle_limits(action.get("task_constraints") or action)
    if context is None or len(context["history"]) < limits["progress_cycles"]-1:
        return
    guards = progress_guards(context["guards"])
    command = describe(model, plan["native_start"], plan["native_target"])
    # Predict perfect tracking for this candidate. Jetson still verifies measured response.
    history = context["history"] + [dict(commanded=command, achieved=command)]
    reason = progress_outcome(history, measured_response=False, negligible=guards["negligible"],
                              reversing=guards["reversing"], limits=limits)
    if reason:
        raise ValueError(f"Predicted task progress guard: {reason}; request a fresh observation")


def progress_outcome(history, *, measured_response=True, negligible=True, reversing=True, limits=CYCLE_DEFAULTS):
    """Evidence of response only, never proof of task completion."""
    count=limits["progress_cycles"]
    recent = history[-count:]
    if len(recent) < count:
        return None
    command = [np.asarray(item['commanded']['features']) for item in recent]
    actual = [np.asarray(item['achieved']['features']) for item in recent]
    if measured_response and all(np.linalg.norm(c) >= 1. and np.linalg.norm(a) < limits["response_percent"]/100. * np.linalg.norm(c)
           for c, a in zip(command, actual)):
        return 'Robot did not follow the target'
    # Encoder/feedback jitter cannot make three negligible commands productive.
    # Meaningful orientation-only and jaw-only commands use the same scaled
    # feature vector and remain eligible for the response checks above.
    if negligible and all(np.linalg.norm(c) < 1. for c in command):
        return 'No feasible movement: three negligible planned moves' if count==3 else f'No feasible movement: {count} negligible planned moves' 
    lengths = sum(np.linalg.norm(a) for a in actual)
    if (reversing and lengths >= count and np.linalg.norm(sum(actual)) < .25 * lengths
            and any(np.dot(a, b) < 0 for a, b in zip(actual, actual[1:]))):
        return 'Repeated reversing predictions'
    return None
