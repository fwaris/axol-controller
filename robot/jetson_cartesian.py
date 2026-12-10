"""Cartesian Cosmos trajectories for the local Axol executor."""
import json
import math
import subprocess
import time

import numpy as np

from arm_model import MAX_ACCEL, MAX_TIP_SPEED, MAX_VEL, RATE
from cartesian_preview import bind, poses
from continuous_trajectory import reconstruct
from jetson_pose import worker_path
from native_actions import ARM_SLOTS, GRIP_SLOTS, LINKS, JOINT_TARGET_POLICY, TASK_EXECUTION_POLICY
from preparation_kinematics import all_tips, transforms, tips
from task_surface_retarget import _minimum_lift, _quaternion, MAXIMUM_LIFT, PATH_RESERVE
from task_trajectory import check_dynamics
from tip_height import arm_surface_lows, bind_height, height_floor, MARGIN, RETARGET_POLICY, VERSION


def resolve(model, seed, targets, jaws):
    lines = [json.dumps(seed.tolist())]
    for side in range(2):
        for pose in targets[:, side]:
            x, y, z, w = _quaternion(pose[:3, :3])
            lines.append(json.dumps([*pose[:3, 3], w, x, y, z], allow_nan=False))
    result = subprocess.run([str(worker_path()), "--cartesian-chunk", str(model.path)],
                            input="\n".join(lines)+"\n", text=True, capture_output=True, timeout=10)
    if result.returncode:
        raise ValueError("Jetson tool alignment failed: " + result.stderr.strip()[:300])
    arms = np.asarray(json.loads(result.stdout))
    if arms.shape != (2,32,7) or not np.isfinite(arms).all():
        raise ValueError("Invalid Jetson Cartesian solver reply")
    return np.column_stack((arms[0], jaws[:,0], arms[1], jaws[:,1]))


def mink_resolver(model, seed):
    try:
        from almond_axol.kinematics import KinematicsConfig
        from almond_axol.kinematics.mink_backend import MinkKinematicsSolver
        from almond_axol.settings import load_store, shared_config
    except ImportError as exc:
        raise ValueError(f"Selected Mink IK is unavailable: {exc}") from exc

    config = shared_config(KinematicsConfig, "teleop", "kinematics", store=load_store())
    solver = MinkKinematicsSolver(config)
    links = ("left_gripper", "right_gripper")
    solver.set_posture_pose(seed.copy())

    def solve(targets, jaws):
        q = seed.copy()
        rows = []
        for index, goal in enumerate(targets):
            poses_for_sdk = [(frame[:3, 3], frame[:3, :3]) for frame in goal]
            for _ in range(40):
                q = np.asarray(solver.ik(q, *poses_for_sdk), dtype=float)
                model.validate(q)
                frames = model.transforms(q)
                actual = np.stack([frames[link] for link in links])
                distance = np.linalg.norm(actual[:, :3, 3] - goal[:, :3, 3], axis=1)
                cosine = (np.einsum("ijk,ijk->i", actual[:, :3, :3], goal[:, :3, :3]) - 1) / 2
                angle = np.degrees(np.arccos(np.clip(cosine, -1, 1)))
                if np.all(distance <= .001) and np.all(angle <= 5):
                    break
            else:
                raise ValueError(f"Mink IK missed Cosmos row {index}: left {distance[0]*1000:.2f} mm, "
                                 f"{angle[0]:.2f} deg; right {distance[1]*1000:.2f} mm, {angle[1]:.2f} deg")
            rows.append(np.r_[q[:7], jaws[index, 0], q[7:], jaws[index, 1]])
        return np.asarray(rows)

    return solve


def cartesian_task(request, simulate, limits):
    from app_motion_bridge import accept_plan, digest
    from app_motion_model import collision_context, model_bundle

    began = time.perf_counter()
    action = request["action"]
    binding = action["cartesian"]
    model, solver, _, _ = collision_context(simulate)
    profile = model_bundle(simulate)["profile_id"]
    source = np.asarray(action["state"])
    bind(binding, dict(id=action["observation_id"], seen=binding["capture_time_s"], state=source), model)
    if action.get("continuity_version") != 1 or action["actions"] != binding["actions"]:
        raise ValueError("Matching Cartesian streaming action contract required")
    floor = height_floor(action)
    if floor is None:
        raise ValueError("Set the table height before starting a Jetson Cartesian task")
    transmitted = np.asarray(action["tool_targets"],dtype=float)
    if transmitted.shape != (32,20):
        raise ValueError("Expected 32 dual-tool alignments")
    targets = poses(transmitted)
    expected = poses(binding["anchor"]) @ poses(binding["actions"])
    if (not np.allclose(targets,expected,rtol=0,atol=1e-8)
            or not np.array_equal(transmitted[:,[9,19]], np.asarray(binding["actions"])[:,[9,19]])):
        raise ValueError("Tool targets differ from the observed Cosmos prediction")
    jaws = np.clip(np.asarray(binding["actions"])[:,[9,19]],0,1)
    seed = source[ARM_SLOTS]
    solve = mink_resolver(model, seed) if limits.get("mink_task_ik") else (
        lambda goals, openings: resolve(model, seed, goals, openings))
    raw = solve(targets, jaws)
    # Compute the minimum upward adjustment using actual calibrated gripper surfaces.
    frames = transforms(model,raw[:,ARM_SLOTS])
    lifts = np.zeros((32,2))
    for i,side in enumerate(("left","right")):
        for k,frame in enumerate(frames[side+"_gripper"]):
            lifts[k,i] = _minimum_lift(model,side,frame,floor)
    if np.max(lifts)>MAXIMUM_LIFT:
        raise ValueError("Tool target requires more than the permitted table adjustment")
    rows = raw
    original = np.stack([frames[side+"_gripper"] for side in ("left","right")],axis=1)
    for _ in range(10):
        surfaces = arm_surface_lows(model,frames)
        deficit = np.stack([floor+MARGIN+PATH_RESERVE-np.minimum.reduce(
            [height for part,height in surfaces if part.startswith(side+"_")])
            for side in ("left","right")],axis=1)
        if not np.any(deficit>0.) and (rows is not raw or not lifts.any()):
            break
        adjustment = np.where(deficit>0.,deficit+.0002,0.)
        if rows is raw:
            lifts = np.maximum(lifts,adjustment)
        else:
            lifts += adjustment
        if np.max(lifts)>MAXIMUM_LIFT:
            raise ValueError("Full-arm table clearance requires more than the permitted tool lift")
        raised = original.copy()
        raised[:,:,2,3] += lifts
        rows = solve(raised, jaws)
        frames = transforms(model,rows[:,ARM_SLOTS])
    return timed_task(model,solver,profile,request,rows,limits,began,binding,raw,lifts)


def validate_limits(limits):
    if not isinstance(limits,dict) or any(type(limits.get(k)) not in (int,float)
            or not math.isfinite(limits[k]) or limits[k]<=0 for k in ("velocity","acceleration","tip","elbow")):
        raise ValueError("Finite positive controller task motion limits required")


def effective_solved_limits(limits):
    validate_limits(limits)
    velocity = min(.5 * MAX_VEL, limits["velocity"])
    return dict(velocity=velocity, elbow=min(velocity, limits["elbow"]),
                acceleration=min(.5 * MAX_ACCEL, limits["acceleration"]),
                tip=min(.5 * MAX_TIP_SPEED, limits["tip"]))


def solved_task(model,solver,profile,request,chunk):
    from native_actions import validate_native
    from arm_model import vector
    action=request["action"]
    count=chunk.get("solved_count")
    channels = model.names[:7] + ["left_gripper"] + model.names[7:] + ["right_gripper"]
    if chunk.get("joint_order") != channels:
        raise ValueError("Solved chunk joint order differs from the robot model")
    if (type(chunk.get("solved_joint_version")) is not int or chunk["solved_joint_version"]!=1
            or chunk.get("model_id")!=model.id or chunk.get("profile_id")!=profile
            or any(chunk.get(k)!=action[k] for k in ("run_id","observation_id"))
            or chunk.get("parent_plan_id")!=(action.get("splice") or {}).get("parent_plan_id")
            or chunk.get("source_count")!=32 or type(count) is not int or not 1<=count<=32
            or not isinstance(chunk.get("rows"),list) or len(chunk["rows"])!=count):
        raise ValueError("Invalid solved joint chunk binding or count")
    if height_floor(action) is None:
        raise ValueError("Set the table height before planning a workstation joint chunk")
    rows=np.asarray([validate_native(model,vector(row,16).tolist()) for row in chunk["rows"]])
    limits=action["solved_joint_limits"]
    validate_limits(limits)
    if np.any(rows[:,ARM_SLOTS]<model.limits[:,0]) or np.any(rows[:,ARM_SLOTS]>model.limits[:,1]):
        raise ValueError("Solved waypoint exceeds the URDF joint limits")
    source=list(action["state"])
    if action.get("splice") is None:
        start=vector(request["start"],14)
        source[:7],source[8:15]=start[:7].tolist(),start[7:].tolist()
        if "measured_grippers" in request:
            jaws = vector(request["measured_grippers"], 2)
            if np.any((jaws < 0) | (jaws > 1)):
                raise ValueError("Measured grippers outside the unit interval")
            source[7], source[15] = jaws.tolist()
        if "task_constraints" in action:
            from task_completion import check_observed_pose, cycle_limits
            check_observed_pose(source, action["state"], cycle_limits(action.get("task_constraints") or action))
    fraction = chunk.get("approach_fraction")
    if fraction is not None:
        from sequential_cycle import strategy
        if action.get("splice") is not None or not strategy(action):
            raise ValueError("Partial approach requires a stationary observe/move/hold cycle")
        if count != 1:
            raise ValueError("Partial approach requires exactly one solved row")
        if type(fraction) not in (int,float) or fraction not in (.75,.5,.25,.125,.0625,.03125,.015625):
            raise ValueError("Unsupported partial approach fraction")
        if not np.array_equal(rows[0,GRIP_SLOTS], np.asarray(action["state"])[GRIP_SLOTS]):
            raise ValueError("Partial approach must preserve both observed jaw targets")
        # Hold the accepted current reading throughout, including the stop.
        rows[0,GRIP_SLOTS] = np.asarray(source)[GRIP_SLOTS]
    action=dict(action,state=source,actions=rows.tolist(),solved_count=count,approach_fraction=fraction)
    request=dict(request,action=action)
    return timed_task(model,solver,profile,request,rows,limits,time.perf_counter())


def solved_preview_action(observation, state, run_id, chunk, age):
    action = dict(kind="task_visualization", state=state, actions=None,
                  solved_joint_version=1, solved_preview=chunk, run_id=run_id,
                  observation_id=observation["id"], solved_joint_limits=observation["solved_joint_limits"],
                  preview_strategy=observation["preview_strategy"], age_seconds=age,
                  measured_start=state[:7]+state[8:15], workspace=observation.get("workspace"),
                  table_mode=observation.get("table_mode","model_led"))
    if "task_constraints" in observation:
        action["task_constraints"] = observation["task_constraints"]
    return bind_height(action, observation)


def solved_preview_request(action):
    from sequential_cycle import STRATEGY
    candidate=dict(action,kind="task_policy",operator_direct=True,operator_token=action["run_id"],
                   joint_target_policy=JOINT_TARGET_POLICY,task_execution_policy=TASK_EXECUTION_POLICY,
                   observation_budget=dict(version=1,age_seconds=action["age_seconds"],force_prefix=False),
                   latency_budget=0.)
    if action["preview_strategy"]==STRATEGY: candidate["execution_strategy"]=STRATEGY
    else: candidate["continuity_version"]=1
    chunk=candidate.pop("solved_preview")
    return dict(start=action["measured_start"],action=candidate),chunk


def solved_preview(action,simulate):
    from app_motion_model import model_bundle,collision_context
    model,solver,_,_=collision_context(simulate)
    profile=model_bundle(simulate)["profile_id"]
    request,chunk=solved_preview_request(action)
    result=solved_task(model,solver,profile,request,chunk)
    frames=transforms(model,np.asarray(result["path"])[np.rint(np.linspace(0,len(result["path"])-1,33)).astype(int)])
    hands=tips(frames)
    points=[frames[n][:,:3,3] for n in LINKS[:8]]+[hands[:,0]]+[frames[n][:,:3,3] for n in LINKS[8:]]+[hands[:,1]]
    return dict(visualization_only=True,model_id=model.id,duration=result["duration"],links=np.stack(points,axis=1).tolist())


def timed_task(model,solver,profile,request,rows,limits,began,binding=None,raw=None,lifts=None):
    from app_motion_bridge import accept_plan, digest
    from sequential_cycle import strategy, ordered_rows, MAX_SECONDS, ENDPOINT_HOLD_SECONDS, BUDGET_VERSION, ENDPOINT_HOLD_VERSION
    action=request["action"]
    source=np.asarray(action["state"])
    sequential=strategy(action)
    if sequential: rows=ordered_rows(source,rows)
    # Conservative initial clock; verify derivatives and both hand speeds after blending.
    delta = np.abs(np.diff(np.vstack((source,rows)),axis=0))
    effective = effective_solved_limits(limits)
    velocity = np.full(14, effective["velocity"])
    velocity[[3,10]] = effective["elbow"]
    acceleration, tip_speed = effective["acceleration"], effective["tip"]
    spans = np.maximum.reduce([np.full(len(rows),1/RATE), 2*(delta[:,ARM_SLOTS]/velocity).max(axis=1),
        np.sqrt(6*delta[:,ARM_SLOTS].max(axis=1)/acceleration), 2*delta[:,GRIP_SLOTS].max(axis=1)/.1,
        np.sqrt(6*delta[:,GRIP_SLOTS].max(axis=1)/.2)])
    splice = action.get("splice")
    offset = splice["elapsed"] if splice else 0.
    budget = action["observation_budget"]
    from task_completion import cycle_limits
    guards=cycle_limits(action.get("task_constraints") or action)
    window = min(24.,guards["age_s"]-1.-budget["age_seconds"]-(splice["handoff_delay"] if splice else 0.))
    window-=budget.get("delivery_reserve_seconds",0.)
    if sequential: window=min(window-ENDPOINT_HOLD_SECONDS,guards["cycle_seconds"]-ENDPOINT_HOLD_SECONDS)
    blend = 1. if splice else 0.
    for attempt in range(10):
        # Observe/move/hold requests the next observation after settling. Only
        # a streaming successor needs motion time reserved for parallel inference.
        lookahead = 0. if sequential else action["latency_budget"]
        # The final half-second of source time is used by the braking curve.
        # Round the requested finish up to a servo tick so a complete row
        # receives its crossing, while rounding the freshness window down.
        requested = max(2.,blend+2.,lookahead+2.,spans.sum()-offset+.5)
        duration = min(math.floor(window*RATE), math.ceil(requested*RATE))/RATE
        if duration<2 or (splice and blend+1>=duration):
            raise ValueError("Insufficient fresh time for a stopped Cartesian successor")
        q,v,a = reconstruct(source,rows,spans,offset,blend,splice,duration)
        try:
            check_dynamics(q,v,a)
            if (np.any(np.abs(v[:,ARM_SLOTS])>velocity+1e-9)
                    or np.any(np.abs(a[:,ARM_SLOTS])>acceleration+1e-9)):
                raise ValueError("Cartesian prefix exceeds controller joint limits")
            path=q[:,ARM_SLOTS]
            hands=all_tips(model,path)
            if np.linalg.norm(np.diff(hands,axis=0),axis=2).max()*RATE>tip_speed:
                raise ValueError("Cartesian prefix exceeds hand speed reserve")
            if sequential:
                from sequential_cycle import MAX_TRAVEL
                if np.any(np.linalg.norm(np.diff(hands,axis=0),axis=2).sum(axis=0)>guards["travel_mm"]/1000.):
                    raise ValueError("Sequential travel exceeds controller cycle budget")
            break
        except ValueError:
            if attempt==9: raise
            spans *= 1.4
            blend *= 1.25
    motion_duration=duration
    if sequential:
        stationary=round(ENDPOINT_HOLD_SECONDS*RATE)
        q=np.vstack((q,np.repeat(q[-1:],stationary,axis=0)))
        v=np.vstack((v,np.zeros((stationary,16))))
        a=np.vstack((a,np.zeros((stationary,16))))
        path=q[:,ARM_SLOTS]
        duration+=ENDPOINT_HOLD_SECONDS
    indices=list(range(0,len(q),12))
    if indices[-1]!=len(q)-1: indices.append(len(q)-1)
    preview=transforms(model,path[indices])
    ends=tips(preview)
    points=[preview[n][:,:3,3] for n in LINKS[:8]]+[ends[:,0]]+[preview[n][:,:3,3] for n in LINKS[8:]]+[ends[:,1]]
    plan=dict(planner="axol_jetson", collision_profile=profile,model_id=model.id,task=True,returning=False,
        start=path[0].tolist(),target=path[-1].tolist(),rate=RATE,preview_rate=RATE/12,duration=duration,path=path.tolist(),
        native_start=q[0].tolist(),native_target=q[-1].tolist(),path16=q.tolist(),velocity16=v.tolist(),acceleration16=a.tolist(),
        links=np.stack(points,axis=1).tolist(),tip_start=hands[0].tolist(),tip_target=hands[-1].tolist(),
        workspace=action["workspace"],table_mode=action["table_mode"],run_id=action["run_id"],observation_id=action["observation_id"],
        joint_target_policy=JOINT_TARGET_POLICY,joint_correction_count=0,task_execution_policy=TASK_EXECUTION_POLICY,
        observation_budget=budget,fresh_after_hold=action.get("continuity_version")!=1,start_at=splice["start_at"] if splice else None,
        task_trajectory=dict(version=1,rows=rows.tolist(),segment_seconds=spans.tolist(),offset_seconds=offset,
                             blend_seconds=blend,parent_plan_id=splice["parent_plan_id"] if splice else "",smoothing_weight=0.))
    if action.get("continuity_version")==1: plan["continuity_version"]=1
    if sequential:
        plan.update(execution_strategy=action["execution_strategy"],sequential_cycle_version=BUDGET_VERSION,
                    endpoint_hold=dict(version=ENDPOINT_HOLD_VERSION,seconds=ENDPOINT_HOLD_SECONDS,motion_seconds=motion_duration))
    if binding is not None:
        plan.update(cartesian_ik=dict(binding=binding,version=1,execution="continuous_v1",resolved_actions=raw.tolist()),
                    surface_repair=dict(version=VERSION,policy=RETARGET_POLICY,maximum_lift=MAXIMUM_LIFT,trajectory_reserve=PATH_RESERVE,
                                        rows=rows.tolist(),accepted_steps=32,hand_lifts=lifts.tolist()))
    else:
        # During a blend the servo follows the join, not the source rows whose
        # reference times precede it. Keep only crossings on the actual path.
        ends=np.cumsum(spans)[1::2] if sequential else np.cumsum(spans)
        skipped=int(np.searchsorted(ends,offset+blend,side="left"))
        t=np.arange(round(motion_duration*RATE)+1)/RATE
        u=np.clip(t-(motion_duration-1.),0.,1.)
        clock=offset+np.where(t<=motion_duration-1.,t,motion_duration-1.+u-u**3+.5*u**4)
        marks=np.searchsorted(clock,ends[skipped:],side="left")
        plan.update(solved_joint_version=1,source_count=32,solved_count=action["solved_count"],
                    source_row_start=skipped,source_row_samples=[] if action.get("approach_fraction") is not None else marks[marks<len(clock)].tolist())
    bind_height(plan,action)
    text=json.dumps(request,separators=(",",":"),allow_nan=False)
    plan["digest"]=digest(text,profile,plan)
    planned = time.perf_counter()
    stages = {}
    accepted = accept_plan(model,solver,request,text,profile,plan,{},expected_planner="axol_jetson",stages=stages)
    accepted["_planner_timings"] = dict(desktop_submission=binding is None,jetson_plan_seconds=planned-began,
        robot_validation_seconds=time.perf_counter()-planned,validation_stages=stages)
    return accepted
