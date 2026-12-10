"""Session-bound task completion tolerance; never changes live safety guards."""
import math
import os

VERSION = 2
DEFAULT_JOINT_DEGREES = .60
MIN_JOINT_DEGREES = .10
MAX_JOINT_DEGREES = 1.00

CYCLE_GUARD_CHOICES = dict(pose_gap_ms=(50,75,100), pose_offset_ms=(25,50), progress_cycles=(2,3), response_percent=(40,30,20), rejection_count=(1,2,3), extra_body_mm=(5,2,0), camera_skew_ms=(75,100,150), capture_age_ms=(250,400,500), transfer_ms=(2000,3500,5000), cycle_seconds=(4,6,8), travel_mm=(10,20,30), jaw_permille=(5,10),
    reserve_mm=(10,8,5), stable_ms=(500,300,200), age_s=(10,20,30),
    start_joint_mdeg=(250,500), start_jaw_permille=(10,20))
CYCLE_DEFAULTS = {key: choices[-1] for key, choices in CYCLE_GUARD_CHOICES.items()}


def cycle_limits(source):
    selected = (source or {}).get("task_guard_limits")
    if selected is None:
        return CYCLE_DEFAULTS
    if (not isinstance(selected, dict) or selected.keys() != CYCLE_DEFAULTS.keys()
            or any(type(selected[k]) is not int or selected[k] not in v for k,v in CYCLE_GUARD_CHOICES.items())):
        raise ValueError("Invalid bounded cycle guard settings; reconnect matching software")
    return selected


def position_tolerance(source):
    value = source.get("endpoint_position_tolerance_mm", 3)
    if type(value) not in (int, float) or value not in (3, 4):
        raise ValueError("Cycle endpoint position tolerance must be 3 or 4 mm")
    return float(value)


def validate_joint_degrees(value):
    if (type(value) not in (int,float) or not math.isfinite(value)
            or not MIN_JOINT_DEGREES <= value <= MAX_JOINT_DEGREES):
        raise ValueError('Maximum endpoint angular error must be between 0.10 and 1.00 degrees')
    return float(value)

def parse_joint_degrees(value):
    try:
        return validate_joint_degrees(float(value))
    except (TypeError,ValueError,OverflowError):
        raise ValueError('Maximum endpoint angular error must be between 0.10 and 1.00 degrees') from None

def configured_joint_degrees():
    return parse_joint_degrees(os.environ.get('AXOL_CONTROLLER_ENDPOINT_JOINT_DEGREES',str(DEFAULT_JOINT_DEGREES)))


START_JOINT_DEGREES = .5
START_JAW = .02


def check_observed_pose(actual, expected, limits=None):
    limits = CYCLE_DEFAULTS if limits is None else limits
    import numpy as np
    from native_actions import ARM_SLOTS, GRIP_SLOTS
    difference = np.abs(np.asarray(actual) - np.asarray(expected))
    if (not np.all(np.isfinite(difference)) or np.max(difference[ARM_SLOTS]) > math.radians(limits["start_joint_mdeg"]/1000.)
            or np.max(difference[GRIP_SLOTS]) > limits["start_jaw_permille"]/1000.):
        raise ValueError("Arms or grippers moved; observe and predict again")


def task_constraints(source, model_id, joint_tolerance, tracking_limit, authority_ms, contact_limit):
    """Freeze the robot's effective task policy after applying controller settings."""
    from jetson_cartesian import effective_solved_limits
    from arm_model import RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED
    from task_surface_retarget import PATH_RESERVE, MAXIMUM_LIFT
    from copy import deepcopy
    from app_motion_bridge import solved_validator_revision
    from sequential_cycle import ENDPOINT_HOLD_SECONDS
    from native_actions import TASK_OBSERVATION_TIMEOUT, TASK_OBSERVATION_RESERVE
    from tip_height import height_floor, MARGIN
    limits = cycle_limits(source)
    return dict(task_guard_limits=dict(limits), version=1, revision=solved_validator_revision(), model_id=model_id,
                run_id=source["id"], strategy=source.get("execution_strategy"),
                table_mode=source.get("table_mode"), workspace=deepcopy(source.get("workspace")),
                floor_m=height_floor(source), table_margin_m=MARGIN,
                planner=dict(rate_hz=RATE, max_joint_velocity=MAX_VEL, max_joint_acceleration=MAX_ACCEL,
                             max_tip_speed=MAX_TIP_SPEED, path_reserve_m=PATH_RESERVE,
                             max_retarget_lift_m=MAXIMUM_LIFT),
                joint_limits=deepcopy(source.get("solved_joint_limits")),
                effective_joint_limits=(effective_solved_limits(source["solved_joint_limits"])
                                        if source.get("solved_joint_limits") is not None else None),
                progress=deepcopy(source.get("progress_guards")),
                cycle=dict(max_seconds=limits["cycle_seconds"], max_travel_m=limits["travel_mm"]/1000.,
                           hold_seconds=ENDPOINT_HOLD_SECONDS),
                observation=dict(max_age_s=limits["age_s"], reserve_s=TASK_OBSERVATION_RESERVE),
                endpoint=dict(joint_deg=validate_joint_degrees(joint_tolerance), position_mm=position_tolerance(source),
                              orientation_deg=validate_joint_degrees(joint_tolerance), jaw=limits["jaw_permille"]/1000.,
                              clearance_m=limits["reserve_mm"]/1000., stable_s=limits["stable_ms"]/1000.),
                start=dict(joint_deg=limits["start_joint_mdeg"]/1000., jaw=limits["start_jaw_permille"]/1000.),
                measured=dict(tracking_deg=tracking_limit, authority_ms=authority_ms,
                              contact_limit=contact_limit))


def check_task_constraints(model, action, plan):
    from app_motion_bridge import solved_validator_revision
    from sequential_cycle import endpoint_response, endpoint_failure_summary, STRATEGY
    from tip_height import height_floor
    contract = action.get("task_constraints")
    if contract is None:
        return
    if (contract.get("version") != 1 or contract.get("revision") != solved_validator_revision()
            or contract.get("model_id") != model.id or contract.get("run_id") != action.get("run_id")
            or contract["strategy"] != action.get("execution_strategy")
            or contract["floor_m"] != height_floor(action) or contract["workspace"] != action.get("workspace")
            or contract["table_mode"] != action.get("table_mode")
            or contract["joint_limits"] != action.get("solved_joint_limits")
            or ("preflight_progress" in action and contract["progress"] != action["preflight_progress"]["guards"])):
        raise ValueError("Jetson task constraints changed; stop and start a fresh task with matching software")
    effective = task_constraints(dict(action, id=action.get("run_id"), task_guard_limits=cycle_limits(contract), progress_guards=contract["progress"], endpoint_position_tolerance_mm=contract["endpoint"]["position_mm"]),
        model.id, contract["endpoint"]["joint_deg"], contract["measured"]["tracking_deg"],
        contract["measured"]["authority_ms"], contract["measured"]["contact_limit"])
    if contract != effective:
        raise ValueError("Unsupported effective Jetson task constraints; reconnect matching software")
    if "task_remaining_s" in action and plan["duration"] > action["task_remaining_s"]:
        raise ValueError("Task deadline leaves insufficient time for this complete trajectory")
    if contract["strategy"] == STRATEGY:
        # Predict the achievable geometry at the commanded stop. Real tracking and
        # the continuous settling interval still require fresh encoder measurements.
        tolerance = contract["endpoint"]["joint_deg"]
        target = plan["native_target"]
        result = endpoint_response(model, target, target, contract["floor_m"], tolerance,
                                   full_arm=action.get("solved_joint_version") == 1, position_mm=contract["endpoint"]["position_mm"], limits=cycle_limits(contract))
        if not result["settled"]:
            raise ValueError("Planned endpoint cannot settle: " + endpoint_failure_summary(result, tolerance))
