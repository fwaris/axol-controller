"""Robot-local straight joint-space pose candidate, checked by the SDK before use."""
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np

from arm_model import RATE, vector
from native_actions import LINKS
from preparation_geometry import DEFAULT_PROFILES, DEFAULT_DESTINATIONS, asset, default_pose_target, scene_default_pose_target
from preparation_kinematics import all_tips, transforms, tips


def worker_path():
    worker = Path(__file__).with_name("axol-jetson")
    if os.name == "nt":
        worker = Path(os.environ.get("AXOL_JETSON_WORKER", str(
            Path(__file__).resolve().parents[1] / "native/axol-jetson/target/release/axol-jetson.exe")))
    if not worker.is_file():
        raise ValueError("Rust Jetson worker missing; build and deploy the matching controller")
    return worker


def trajectory(model, start, goal, limits):
    worker = worker_path()
    with subprocess.Popen([str(worker)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as process:
        def send(message):
            process.stdin.write(json.dumps(message, allow_nan=False).encode() + b"\n")
            process.stdin.flush()

        def receive():
            line = process.stdout.readline(1025)
            if not line:
                raise ValueError("Rust Jetson planner: " + process.stderr.read(512).decode(errors="replace"))
            if not line.endswith(b"\n") or len(line) > 1024:
                raise ValueError("Invalid Jetson worker reply")
            return json.loads(line)

        try:
            send(dict({k: limits[k] for k in ('elbow', 'velocity', 'acceleration', 'tip')}, version=1, mode="named_pose", rate=RATE, stage_ticks=150*RATE, total_ticks=600*RATE))
            if receive() != dict(ready="named_pose", version=1):
                raise ValueError("Incompatible Jetson worker")
            send(dict(start=start.tolist(), goal=goal.tolist()))
            parts, ends = [], []
            candidate = None
            used = 0
            while True:
                reply = receive()
                if reply == {"complete": True} and ends and candidate is None:
                    break
                if "candidate_ticks" in reply:
                    ticks = reply["candidate_ticks"]
                    if type(ticks) is not int or not 1 <= ticks <= 150*RATE:
                        raise ValueError("Invalid Jetson candidate length")
                    size = (ticks+1)*14*8
                    raw = process.stdout.read(size)
                    if len(raw) != size:
                        raise ValueError("Incomplete Jetson candidate")
                    candidate = np.frombuffer(raw, dtype="<f8").reshape((-1,14))
                    hands = all_tips(model, candidate)
                    send(dict(peak_tip=float(np.linalg.norm(np.diff(hands, axis=0), axis=2).max()*RATE)))
                elif (candidate is not None and reply.get("accepted_end_tick") == used + len(candidate)-1
                      and reply["accepted_end_tick"] <= 600*RATE):
                    used = reply["accepted_end_tick"]
                    parts.append(candidate[1:] if parts else candidate)
                    ends.append(used/RATE)
                    candidate = None
                else:
                    raise ValueError("Invalid Jetson timing response")
            if process.wait(timeout=2) != 0:
                raise ValueError("Jetson planner exited before completing the path")
            return np.vstack(parts), ends
        finally:
            if process.poll() is None:
                process.kill()


def transfer_points(model, start, goal, profile):
    calibration = asset("training_ready_pose.json", model.id).get("vr_table_routes", {}).get(model.id)
    if calibration:
        vr_profile = DEFAULT_DESTINATIONS["vr_ready"]
        vr = default_pose_target(vr_profile, model.id)
        via = [vector(q, 14) for q in calibration["waypoints"]]
        endpoints = [vector(q, 14) for q in calibration["table_endpoints"]]
        if (profile != vr_profile and any(np.array_equal(goal, q) for q in endpoints)
                and np.max(np.abs(start - vr)) <= np.deg2rad(calibration["near_vr_degrees"])):
            return [start] + ([] if np.array_equal(start, vr) else [vr]) + via + [goal]
        if profile == vr_profile and any(np.max(np.abs(start - q)) <= np.deg2rad(
                calibration["near_table_degrees"]) for q in endpoints):
            return [start, *reversed(via), goal]
    return [start, goal]


def named_trajectory(model, start, goal, profile, limits):
    points = transfer_points(model, start, goal, profile)
    parts, stages = [], []
    for a, b in zip(points, points[1:]):
        path, ends = trajectory(model, a, b, limits)
        offset = stages[-1] if stages else 0.
        stages.extend(offset + end for end in ends)
        if stages[-1] + .2 * (len(stages) - 1) > 600. + 1e-8:
            raise ValueError("Named transfer exceeds the total duration limit")
        parts.append(path[1:] if parts else path)
    return np.vstack(parts), stages


def named_pose(request, simulate, limits):
    from app_motion_bridge import accept_plan, digest
    from app_motion_model import collision_context, model_bundle
    from sdk_reset import configured_rest_pose

    began = time.perf_counter()
    action = request["action"]
    profile = action["kind"]
    if profile not in DEFAULT_PROFILES:
        raise ValueError("Jetson direct planner requires a named pose")
    model, solver, _, _ = collision_context(simulate)
    profile_id = model_bundle(simulate)["profile_id"]
    start, adjustments = model.planning_pose(vector(request["start"], 14), "start")
    goal = scene_default_pose_target(profile, model, action)
    model.validate(goal)
    path, stages = named_trajectory(model, start, goal, profile, limits)
    sample = path[np.rint(np.linspace(0, len(path)-1, 33)).astype(int)]
    frames = transforms(model, sample)
    hands = tips(frames)
    links = ([frames[n][:,:3,3] for n in LINKS[:8]] + [hands[:,0]] +
             [frames[n][:,:3,3] for n in LINKS[8:]] + [hands[:,1]])
    metadata = {key: action[key] for key in ("carry_policy", "default_pose_policy",
                "preparation_binding", "pose_scene_override_policy") if key in action}
    preview = dict(metadata, profile=profile, model_id=model.id, start=start.tolist(),
                   target=goal.tolist(), duration=stages[-1], stages=stages,
                   links=np.stack(links, axis=1).tolist())
    threshold = configured_rest_pose(simulate)[1]
    plan = dict(metadata, planner="axol_jetson", collision_profile=profile_id, model_id=model.id,
                request_id=action["request_id"], start=start.tolist(), target=goal.tolist(),
                path=path.tolist(), duration=stages[-1], rate=RATE, preparation_profile=profile,
                tip_start=np.asarray(model.tips(start)).tolist(), tip_target=np.asarray(model.tips(goal)).tolist(),
                boundary_adjustments=adjustments, preparation_preview=preview, rest_contact_threshold=threshold)
    for key in ("minimum_tip_height", "tip_height_version", "gripper_surface_margin", "gripper_surface_geometry"):
        if key in action:
            plan[key] = action[key]
    if "table_ready_goal_height" in action:
        plan["table_ready_goal_height"] = action["table_ready_goal_height"]
    if "pose_depth_grid" in action:
        plan["depth_request"] = action["request_id"]
    request_text = json.dumps(request, separators=(",", ":"), allow_nan=False)
    preview["digest"] = plan["digest"] = digest(request_text, profile_id, plan)
    ready = time.perf_counter()
    stages = {}
    result = accept_plan(model, solver, request, request_text, profile_id, plan,
                         {"default_contact_threshold": threshold}, stages=stages, expected_planner="axol_jetson")
    result["_planner_timings"] = dict(motion_backend="axol_jetson", robot_plan_seconds=ready-began,
                                      robot_validation_seconds=time.perf_counter()-ready, validation_stages=stages)
    return result
