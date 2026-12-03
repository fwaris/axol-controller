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
    raw = resolve(model, source[ARM_SLOTS], targets, jaws)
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
        rows = resolve(model,source[ARM_SLOTS],raised,jaws)
        frames = transforms(model,rows[:,ARM_SLOTS])
    # Conservative initial clock; verify derivatives and both hand speeds after blending.
    delta = np.abs(np.diff(np.vstack((source,rows)),axis=0))
    velocity = np.full(14,min(.5*MAX_VEL,limits["velocity"]))
    velocity[[3,10]] = np.minimum(velocity[[3,10]],limits["elbow"])
    acceleration = min(.5*MAX_ACCEL,limits["acceleration"])
    tip_speed = min(.5*MAX_TIP_SPEED,limits["tip"])
    spans = np.maximum.reduce([np.full(32,1/RATE), 2*(delta[:,ARM_SLOTS]/velocity).max(axis=1),
        np.sqrt(6*delta[:,ARM_SLOTS].max(axis=1)/acceleration), 2*delta[:,GRIP_SLOTS].max(axis=1)/.1,
        np.sqrt(6*delta[:,GRIP_SLOTS].max(axis=1)/.2)])
    splice = action.get("splice")
    offset = splice["elapsed"] if splice else 0.
    budget = action["observation_budget"]
    window = min(24.,29.-budget["age_seconds"]-(splice["handoff_delay"] if splice else 0.))
    blend = 1. if splice else 0.
    for attempt in range(10):
        duration = math.floor(min(window,max(2.,blend+2.,action["latency_budget"]+2.,spans.sum()-offset+.5))*RATE)/RATE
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
            break
        except ValueError:
            if attempt==9: raise
            spans *= 1.4
            blend *= 1.25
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
        observation_budget=budget,fresh_after_hold=False,continuity_version=1,start_at=splice["start_at"] if splice else None,
        cartesian_ik=dict(binding=binding,version=1,execution="continuous_v1",resolved_actions=raw.tolist()),
        surface_repair=dict(version=VERSION,policy=RETARGET_POLICY,maximum_lift=MAXIMUM_LIFT,trajectory_reserve=PATH_RESERVE,
                            rows=rows.tolist(),accepted_steps=32,hand_lifts=lifts.tolist()),
        task_trajectory=dict(version=1,rows=rows.tolist(),segment_seconds=spans.tolist(),offset_seconds=offset,
                             blend_seconds=blend,parent_plan_id=splice["parent_plan_id"] if splice else "",smoothing_weight=0.))
    bind_height(plan,action)
    text=json.dumps(request,separators=(",",":"),allow_nan=False)
    plan["digest"]=digest(text,profile,plan)
    planned = time.perf_counter()
    stages = {}
    accepted = accept_plan(model,solver,request,text,profile,plan,{},expected_planner="axol_jetson",stages=stages)
    accepted["_planner_timings"] = dict(jetson_plan_seconds=planned-began,
        robot_validation_seconds=time.perf_counter()-planned,validation_stages=stages)
    return accepted
