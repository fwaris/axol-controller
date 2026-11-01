# Numerical preparation planner. No motor, network, or application authority.
import hashlib
import itertools
import json
import math
import time
from pathlib import Path
import numpy as np

RATE = 120
MAX_TOTAL_SECONDS = 600.
_sdk_checker = None
_sdk_solver = None

def asset(name):
    path = Path(__file__).with_name(name)
    if not path.exists() and name == "training_ready_pose.json":
        path = Path(__file__).parents[1] / "src/Axol.Client/Assets/training-ready-pose.json"
    return json.loads(path.read_text(encoding="utf-8"))

class Envelope:
    def __init__(self, model):
        data = asset("preparation_geometry.json")
        if data["model_id"] != model.id:
            raise ValueError("Preparation geometry/model mismatch; calibrate this robot profile")
        self.model = model
        self.boxes = [(name, np.array(list(itertools.product(*zip(box["min"], box["max"])))) )
                      for name, box in data["links"].items()]
    def boxes_at(self, q):
        frames = self.model.transforms(q)
        return [corners @ frames[name][:3,:3].T + frames[name][:3,3] for name,corners in self.boxes]
    def bounds(self, q):
        points = np.concatenate(self.boxes_at(q))
        return np.r_[points.min(axis=0),points.max(axis=0)]
    def check(self, q, limits, table=None):
        boxes = self.boxes_at(q)
        names=[name for name,_ in self.boxes]
        extents=[(b.min(axis=0),b.max(axis=0)) for b in boxes]
        for i,name in enumerate(names):
            if name not in ("left_gripper","right_gripper"):continue
            own=name.split("_")[0]
            adjacent={own+"_"+suffix for suffix in ("w0","w1","w2","w3","gripper")}
            low,high=extents[i]
            for j,other in enumerate(names):
                # The SDK validates torso and same-arm geometry. This extra
                # conservative open-jaw check covers the opposite arm as well.
                if not other.startswith(("right_" if own=="left" else "left_")):continue
                other_low,other_high=extents[j]
                if np.all(high+.005>=other_low) and np.all(other_high+.005>=low):
                    raise ValueError("Conservative open-gripper geometry intersects a nonadjacent link")
        points = np.concatenate(boxes)
        lo,hi = points.min(axis=0),points.max(axis=0)
        if "floor" in limits:
            for name, (lower, _) in zip(names, extents):
                if name.startswith(("left_", "right_")) and not name.endswith("_gripper") and lower[2] < limits["floor"]-1e-6:
                    raise ValueError("Arm floor clearance: " + name)
        if hi[0] > limits["forward"]+1e-7 or max(abs(lo[1]),abs(hi[1])) > limits["side"]+1e-7 or -lo[0] > limits["rear"]+1e-7:
            raise ValueError("Full-link preparation sweep exceeds the confirmed clearance envelope")
        if table is not None:
            for box in boxes:
                low,high = box.min(axis=0),box.max(axis=0)
                if high[0]>=table["near"]-.035 and low[0]<=table["far"]+.035 and high[1]>=table["right"]-.035 and low[1]<=table["left"]+.035 and low[2]<=table["height"]+.035:
                    raise ValueError("Preparation unfold intersects the measured tabletop clearance")
        return np.r_[lo,hi]

def sdk_validate(solver, path, deadline=None):
    global _sdk_checker, _sdk_solver
    if solver is None:
        return
    import jax
    import jax.numpy as jnp
    from preparation_kinematics import ClearanceError
    if _sdk_checker is None or _sdk_solver is not solver:
        from almond_axol.kinematics.model import collision_cost_params
        floors, _ = collision_cost_params(solver.robot, solver.robot_coll, .025)
        floors = np.minimum(floors, np.asarray(
            solver.robot_coll.compute_self_collision_distance(solver.robot, jnp.zeros(14))))
        check = jax.jit(jax.vmap(
            lambda q: solver.robot_coll.compute_self_collision_distance(solver.robot, q)))
        _sdk_checker, _sdk_solver = (floors, check), solver
    floors, check = _sdk_checker
    for offset in range(0, len(path), 128):
        if deadline is not None and time.monotonic() > deadline:
            raise TimeoutError("Preparation SDK validation exceeded the search budget")
        rows = np.array([solver.to_pyroki_order(q) for q in path[offset:offset + 128]])
        count = len(rows)
        rows = np.pad(rows, ((0, 128-count), (0, 0)), mode="edge")
        distances = np.asarray(check(jnp.asarray(rows)))[:count]
        if not np.isfinite(distances).all():
            raise ClearanceError("SDK collision data", f"Non-finite distance near sample {offset}")
        invalid = np.argwhere(distances < floors - .001)
        if len(invalid):
            frame, pair = map(int, invalid[0])
            collision = solver.robot_coll
            mapping = np.asarray(collision._geom_to_link_idx)
            a = collision.link_names[int(mapping[collision.active_idx_i[pair]])]
            b = collision.link_names[int(mapping[collision.active_idx_j[pair]])]
            raise ClearanceError(
                "SDK body clearance",
                f"{a}/{b} at sample {offset+frame}: {distances[frame,pair]*1000:.3f} mm; "
                f"requires {(floors[pair]-.001)*1000:.3f} mm")

def stage_waypoints(start,goal,order):
    current = start.copy()
    result = [current.copy()]
    for index,joint in enumerate(order):
        end = current.copy()
        end[[joint,joint+7]] = goal[[joint,joint+7]]
        if np.max(np.abs(end-current))>1e-9:
            result.append(end)
        current = end
    # Reset wrists only after the arms are lifted/folded; nearby measured wrist
    # offsets must not dip the grippers while still beside the floor.
    if np.max(np.abs(current-goal))>1e-9:result.append(goal.copy())
    return result

def validate_rows(model, envelope, rows, limits, minimum_tips=None, table=None, deadline=None):
    low = np.full(3,np.inf); high = np.full(3,-np.inf)
    for index,q in enumerate(rows):
        if index%128==0 and deadline is not None and time.monotonic()>deadline:
            raise TimeoutError("Preparation search reached its 120-second numerical budget")
        model.validate(q)
        model.cross_arm_clearance(q)
        bounds = envelope.check(q,limits,table)
        low = np.minimum(low,bounds[:3]); high = np.maximum(high,bounds[3:])
        if minimum_tips is not None and np.any(np.array(model.tips(q))[:,2]<minimum_tips-1e-6):
            raise ValueError("Raise would lower a gripper below its measured starting height")
    return dict(forward=float(high[0]),rear=float(max(0,-low[0])),left=float(high[1]),right=float(-low[1]),
                width=float(high[1]-low[1]),minimum_z=float(low[2]))

def retime_stages(model,waypoints):
    from arm_planner import MAX_VEL,MAX_ACCEL
    from preparation_kinematics import retime
    chunks=[];times=[];elapsed=0.
    for start,goal in zip(waypoints,waypoints[1:]):
        distance=np.max(np.abs(goal-start))
        duration=max(1.,distance*1.875/MAX_VEL,math.sqrt(distance*6/MAX_ACCEL))
        t=np.linspace(0,1,int(math.ceil(duration*RATE))+1)
        blend=10*t**3-15*t**4+6*t**5
        chunk=retime(start+(goal-start)*blend[:,None],model)
        duration=(len(chunk)-1)/RATE
        elapsed+=duration
        if elapsed>MAX_TOTAL_SECONDS:
            raise ValueError("Preparation sequence exceeds the 600-second bound")
        chunks.append(chunk if not chunks else chunk[1:])
        times.append(elapsed)
    if not chunks:
        return np.array([waypoints[0],waypoints[0]]),[1/RATE]
    return np.concatenate(chunks),times

def sampled_stages(points):
    # Include samples near both ends; uniform coarse sampling missed small dips
    # before a coordinated lift had gained height. Full retimed validation follows.
    t = np.unique(np.r_[np.linspace(0, 1, 33),
                        np.geomspace(1e-5, .05, 7),
                        1-np.geomspace(1e-5, .05, 7)])
    return np.concatenate([a+(b-a)*t[:, None] for a, b in zip(points, points[1:])])


def gripper_bottoms(model, envelope, q):
    frames = model.transforms(q)
    return {name: float((corners @ frames[name][:3, :3].T + frames[name][:3, 3])[:, 2].min())
            for name, corners in envelope.boxes
            if name in ("left_gripper", "right_gripper")}


def normalization_reference(model, envelope, measured):
    # A near-boundary reading and its SDK-normalized value represent the same
    # measured pose under the existing 0.2-degree encoder allowance. Use their
    # explicit geometric interval, not an unrelated extra height tolerance.
    start, adjustments = model.planning_pose(measured, "start")
    measured_tips = np.array(model.tips(measured))[:, 2]
    start_tips = np.array(model.tips(start))[:, 2]
    measured_bottoms = gripper_bottoms(model, envelope, measured)
    start_bottoms = gripper_bottoms(model, envelope, start)
    minimum = np.minimum(measured_tips, start_tips)
    bottoms = {name: min(measured_bottoms[name], start_bottoms[name]) for name in start_bottoms}
    span = measured + (start-measured)*np.linspace(0, 1, 17)[:, None]
    metadata = dict(
        measured_start=measured.tolist(), boundary_adjustments=adjustments,
        tip_height_change_mm=((start_tips-measured_tips)*1000).tolist(),
        tip_height_reference=minimum.tolist(), gripper_height_reference=bottoms)
    return start, span, minimum, bottoms, metadata


def carry_targets(model):
    result = []
    for angles in itertools.product((-75, -60, -45), (-70, -55), (-120, -90), (100, 120, 140)):
        left = np.radians([*angles, 0, 0, 0])
        goal = np.r_[left, -left]
        frames = model.transforms(goal)
        if (min(tip[2] for tip in model.tips(goal)) >= .67
                and min(frames[s+"_e2"][2, 3] for s in ("left", "right")) >= .65):
            result.append(goal)
    return result


def attitude_rows(model, current, goals):
    from preparation_kinematics import transforms
    targets = np.asarray(goals, dtype=float).copy()
    targets[:, [4, 5, 6, 11, 12, 13]] = 0.
    frames = transforms(model, targets)
    initial = model.transforms(current)
    for side, slots in (("left", (4, 5, 6)), ("right", (11, 12, 13))):
        joints = [next(j for j in model.joints if j[4] == index) for index in slots]
        parent, _, origin, _, _ = joints[0]
        rotation = frames[parent][:, :3, :3] @ origin[:3, :3]
        fixed = np.swapaxes(rotation, 1, 2) @ frames[side+"_gripper"][:, :3, :3]
        relative = (np.swapaxes(rotation, 1, 2) @ initial[side+"_gripper"][:3, :3]
                    @ np.swapaxes(fixed, 1, 2))
        pitch = np.arcsin(np.clip(-relative[:, 2, 0], -1., 1.))
        yaw = np.unwrap(np.arctan2(relative[:, 1, 0], relative[:, 0, 0]))
        roll = np.unwrap(np.arctan2(relative[:, 2, 1], relative[:, 2, 2]))
        basis = np.eye(3)
        signs = []
        for index, (joint, axis) in enumerate(zip(joints, (2, 1, 0))):
            if index:
                basis = basis @ joint[2][:3, :3]
            signs.append((basis @ joint[3])[axis])
        targets[:, list(slots)] = np.column_stack((yaw, pitch, roll))/np.array(signs)
    final = transforms(model, targets)
    if any(not np.allclose(final[s+"_gripper"][:, :3, :3],
                           initial[s+"_gripper"][:3, :3][None], atol=1e-7, rtol=0.)
           for s in ("left", "right")):
        raise ValueError("Pinned wrist attitude decomposition failed")
    return targets


def attitude_wrist_target(model, current, goal):
    return attitude_rows(model, current, np.array([goal]))[0]


def attitude_waypoints(model, current, goal):
    fractions = np.array((.0001, .0005, .001, .0025, .005, .01, .02, .04,
                          .08, .16, .3, .5, .75, 1.))
    rows = current+(goal-current)*fractions[:, None]
    return [current] + list(attitude_rows(model, current, rows))


def gripper_jacobian(model, q, side):
    """World position/rotation Jacobian, including the pinned joint origins."""
    frames = model.transforms(q)
    pose = frames[side+"_gripper"]
    offset = 0 if side == "left" else 7
    columns = []
    for parent, _, origin, axis, index in model.joints:
        if index is not None and offset <= index < offset+7:
            joint = frames[parent] @ origin
            world_axis = joint[:3, :3] @ axis
            columns.append((index, np.r_[np.cross(world_axis, pose[:3, 3]-joint[:3, 3]),
                                          world_axis*.2]))
    return pose, np.array([column for _, column in sorted(columns)]).T


def lift_ik(model, seed, side, target, rotation, deadline):
    """Bounded numerical candidate generation, with no execution authority."""
    selected = slice(0, 7) if side == "left" else slice(7, 14)
    q = seed.copy()
    for _ in range(160):
        if time.monotonic() > deadline:
            raise TimeoutError("Preparation search reached its 120-second numerical budget")
        pose, jacobian = gripper_jacobian(model, q, side)
        angular = sum(np.cross(pose[:3, k], rotation[:, k]) for k in range(3))/2
        error = np.r_[target-pose[:3, 3], angular*.2]
        if (np.linalg.norm(error[:3]) < 1e-10 and np.linalg.norm(angular) < 1e-9
                and np.allclose(pose[:3, :3], rotation, atol=1e-9, rtol=0.)):
            return q
        inverse = np.linalg.solve(jacobian@jacobian.T+np.eye(6)*1e-12, np.eye(6))
        pseudo = jacobian.T@inverse
        step = pseudo@error
        if np.linalg.svd(jacobian, compute_uv=False)[-1] < 1e-5:
            # A straight elbow has no first-order upward direction. Seed the
            # legal folding branch in the nullspace, then solve the full pose.
            fold = np.zeros(7)
            fold[3] = (1 if side == "left" else -1)*max(.0001, np.sqrt(np.linalg.norm(error[:3]))*.5)
            step += (np.eye(7)-pseudo@jacobian)@fold
        step *= min(1., .08/max(np.linalg.norm(step), 1e-12))
        for factor in (1., .5, .25, .125, .0625, .015625):
            trial = q.copy()
            trial[selected] = np.clip(q[selected]+step*factor,
                                      model.limits[selected, 0], model.limits[selected, 1])
            after = model.transforms(trial)[side+"_gripper"]
            turn = sum(np.cross(after[:3, k], rotation[:, k]) for k in range(3))/2
            residual = np.r_[target-after[:3, 3], turn*.2]
            if np.linalg.norm(residual) < np.linalg.norm(error):
                q = trial
                break
        else:
            break
    raise ValueError("Measured-pose upward lift is unreachable with the held gripper attitude")


def cartesian_lift(model, start, height, outward_ratio, deadline):
    """Lift both grippers from their own measurements; never mirror their poses.

    Keep forward position and world attitude fixed. Move outward during the
    first 40 mm, then continue upward. Small initial waypoints resolve the
    straight-elbow singularity without a linearly interpolated attitude dip.
    Every joint interval still needs the ordinary geometry/SDK/retiming checks.
    """
    frames = model.transforms(start)
    current = start.copy()
    points = [current.copy()]
    heights = (1e-7, 1e-6, 1e-5, .0001, .0005, .002, .005, .01, .02,
               .04, .06, .08, .10, .12)
    for z in heights:
        if z > height+1e-9:
            break
        for side, sign in (("left", 1.), ("right", -1.)):
            initial = frames[side+"_gripper"]
            target = initial[:3, 3] + [0., sign*min(z, .04)*outward_ratio, z]
            current = lift_ik(model, current, side, target, initial[:3, :3], deadline)
        points.append(current.copy())
    return points


def coordinated_targets(model, current):
    for back, out, fold, plane, wrist in itertools.product(
            (-10, -25, -35, -45), (-5, -10, -20, -30, -45, -55),
            (5, 10, 20, 40, 60, 90), (0, .25, .5, 1), (0, .25, .5, 1, "attitude")):
        q = current.copy()
        q[[0, 7]] = np.radians([back, -back])
        q[[1, 8]] = np.radians([out, -out])
        q[[3, 10]] = np.radians([fold, -fold])
        q[[2, 9]] = current[[2, 9]] + (np.radians([-90, 90])-current[[2, 9]])*plane
        if wrist == "attitude":
            try:
                q = attitude_wrist_target(model, current, q)
            except ValueError:
                continue
        else:
            q[[4, 5, 6, 11, 12, 13]] = current[[4, 5, 6, 11, 12, 13]]*(1-wrist)
        yield q, wrist == "attitude"


def merged_bounds(a, b):
    left, right = max(a["left"], b["left"]), max(a["right"], b["right"])
    return dict(forward=max(a["forward"], b["forward"]),
                rear=max(a["rear"], b["rear"]), left=left, right=right,
                width=left+right, minimum_z=min(a["minimum_z"], b["minimum_z"]))


def preparation_candidates(model, solver, start, goals, envelope, minimum, bottoms,
                           table, deadline, record, side_limit, rear_limit, start_bounds, floor_level):
    from preparation_kinematics import validate
    def time_left():
        if time.monotonic() > deadline:
            raise TimeoutError("Preparation search reached its 120-second numerical budget")
    def limits_for(goal):
        return dict(forward=max(start_bounds["forward"], envelope.bounds(goal)[3])+.02,
                    side=side_limit, rear=rear_limit, floor=floor_level)
    def candidates_from(prefix, prefix_bounds):
        candidates = []
        for goal in goals:
            limits = limits_for(goal)
            if prefix_bounds["forward"] > limits["forward"] + 1e-7:
                continue
            tails = [[prefix[-1], goal]] + [stage_waypoints(prefix[-1], goal, order)
                                           for order in itertools.permutations(range(4))]
            for tail in tails:
                time_left()
                if len(tail) < 2:
                    continue
                try:
                    tail_bounds = validate(model, envelope, sampled_stages(tail), limits,
                                           minimum, table, deadline, minimum_grippers=bottoms)
                    bounds = merged_bounds(prefix_bounds, tail_bounds)
                    points = prefix + tail[1:]
                    score = (bounds["forward"], bounds["width"], bounds["rear"],
                             sum(np.linalg.norm(b-a) for a, b in zip(points, points[1:])))
                    candidates.append((score, points, limits, tail))
                except ValueError as error:
                    record(error)
        return candidates
    yield sorted(candidates_from([start], start_bounds), key=lambda item: item[0])
    broad = dict(forward=max(start_bounds["forward"],
                             max(envelope.bounds(g)[3] for g in goals))+.02,
                 side=side_limit, rear=rear_limit, floor=floor_level)
    # Fixed absolute joint seeds alone can initially lower an asymmetric held
    # gripper by micrometres. Offer a measured lift when the beam cannot advance;
    # complete open-gripper envelope and SDK body clearances unchanged.
    def adaptive_candidates():
        adaptive = []
        for ratio in (1., 2., 3., 4., 5., 6.):
            for height in (.04, .08, .12):
                time_left()
                try:
                    prefix = cartesian_lift(model, start, height, ratio, deadline)
                    bounds = validate(model, envelope, sampled_stages(prefix), broad,
                                      minimum, table, deadline, minimum_grippers=bottoms)
                    sdk_validate(solver, sampled_stages(prefix), deadline)
                    adaptive.extend(candidates_from(prefix, merged_bounds(start_bounds, bounds)))
                except (ValueError, np.linalg.LinAlgError) as error:
                    record(error)
        return sorted(adaptive, key=lambda item: item[0])
    beam = [([start], start_bounds)]
    for depth in range(3):
        geometric = []
        seen = set()
        for prefix, prefix_bounds in beam:
            current = prefix[-1]
            for q, attitude in coordinated_targets(model, current):
                time_left()
                key = tuple(np.round(q, 7))
                if key in seen or np.max(np.abs(q-current)) < 1e-6:
                    continue
                try:
                    edge = attitude_waypoints(model, current, q) if attitude else [current, q]
                    edge_bounds = validate(model, envelope, sampled_stages(edge), broad,
                                           minimum, table, deadline, minimum_grippers=bottoms)
                    bounds = merged_bounds(prefix_bounds, edge_bounds)
                    height = float(np.array(model.tips(q))[:, 2].min())
                    if height < .03:
                        continue
                    score = (bounds["forward"], -height, bounds["rear"], bounds["width"])
                    geometric.append((score, prefix+edge[1:], len(edge), bounds))
                    seen.add(key)
                except ValueError as error:
                    record(error)
        geometric.sort(key=lambda item: item[0])
        beam = []
        for _, prefix, edge_length, bounds in geometric[:200]:
            time_left()
            try:
                sdk_validate(solver, sampled_stages(prefix[-edge_length:]), deadline)
                beam.append((prefix, bounds))
                if len(beam) >= 8:
                    break
            except ValueError as error:
                record(error)
        if not beam:
            if minimum is not None:
                yield adaptive_candidates()
            return
        candidates = []
        for prefix, bounds in beam:
            candidates.extend(candidates_from(prefix, bounds))
        yield sorted(candidates, key=lambda item: item[0])


def plan(model, solver, request):
    from collections import Counter
    from arm_planner import vector
    from preparation_kinematics import validate, validate_measurement_span
    from policy_trial import LINKS, workspace
    action = request["action"]
    kind = action["kind"]
    reference = asset("training_ready_pose.json")
    if reference["model_id"] != model.id or action.get("model_id") != model.id:
        raise ValueError("Recorded preparation profile belongs to a different model")
    envelope = Envelope(model)
    measured = vector(request["start"], 14)
    start, span, initial_tips, initial_bottoms, normalization = normalization_reference(
        model, envelope, measured)
    goals = carry_targets(model) if kind == "preparation_raise" else []
    table = None
    minimum = initial_tips if kind == "preparation_raise" else None
    bottoms = initial_bottoms if kind == "preparation_raise" else None
    names = [name for name, _ in envelope.boxes]
    support = envelope.boxes_at(start)[names.index("base")]
    floor = float(support[:, 2].min())
    if kind == "preparation_unfold":
        table = workspace(action["workspace"])
        state = reference["native_state"]
        goals = [vector(state[:7]+state[8:15], 14)]
        # The parked model's base support geometry defines its floor plane.
        # Table clearance alone must not permit an unfold detour through it.
        bottoms = {name: floor+.02 for name in initial_bottoms}
    elif kind != "preparation_raise":
        raise ValueError("Unknown preparation profile")
    if not goals:
        raise ValueError("No carry target meets the required hand and elbow heights")
    side = float(action.get("side_limit", 1.))-.02
    rear = float(action.get("rear_limit", .9))-.02
    if not .1 <= side <= .98 or not .1 <= rear <= .88:
        raise ValueError("Preparation clearance must stay within the confirmed 2m side/0.9m rear corridor")
    # Numerical warmup is outside the bounded search. Include the measured-to-
    # normalized uncertainty span in the same collision and geometry checks.
    sdk_validate(solver, np.array([start]))
    broad = dict(forward=max(max(envelope.bounds(q)[3] for q in span),
                             max(envelope.bounds(g)[3] for g in goals))+.02,
                 side=side, rear=rear, floor=floor)
    start_bounds = validate_measurement_span(model, envelope, span, broad, minimum, table,
                                             minimum_grippers=bottoms)
    sdk_validate(solver, span)
    deadline = time.monotonic()+120.
    counts = Counter()
    details = {}
    def record(error):
        key = getattr(error, "constraint", str(error))
        counts[key] += 1
        details[key] = str(error)
    accepted = []
    fully_checked = 0
    try:
        groups = preparation_candidates(model, solver, start, goals, envelope, minimum,
                                        bottoms, table, deadline, record, side, rear, start_bounds, floor)
        for candidates in groups:
            for _, points, limits, tail in candidates:
                if fully_checked >= 8:
                    break
                if time.monotonic() > deadline:
                    raise TimeoutError("Preparation search reached its 120-second numerical budget")
                try:
                    sdk_validate(solver, sampled_stages(tail), deadline)
                    fully_checked += 1
                    path, stages = retime_stages(model, points)
                    bounds = validate(model, envelope, path, limits, minimum, table,
                                      deadline, minimum_grippers=bottoms)
                    bounds = merged_bounds(start_bounds, bounds)
                    sdk_validate(solver, path, deadline)
                    model.validate(path[-1])
                    digest = hashlib.sha256(
                        model.id.encode()+kind.encode()+path.astype("<f8").tobytes()
                        + measured.astype("<f8").tobytes()
                        + json.dumps(table, sort_keys=True).encode()
                        + json.dumps(action.get("preparation_binding"), sort_keys=True).encode()).hexdigest()
                    indices = np.linspace(0, len(path)-1, 33).astype(int)
                    links = []
                    for q in path[indices]:
                        frames = model.transforms(q)
                        tips = model.tips(q)
                        links.append([frames[n][:3, 3].tolist() for n in LINKS[:8]]
                                     + [tips[0].tolist()]
                                     + [frames[n][:3, 3].tolist() for n in LINKS[8:]]
                                     + [tips[1].tolist()])
                    preview = dict(profile=kind, model_id=model.id, digest=digest,
                                   start=start.tolist(), target=path[-1].tolist(),
                                   duration=(len(path)-1)/RATE, stages=stages, bounds=bounds,
                                   limits=limits, links=links, workspace=table,
                                   normalization=normalization,
                                   minimum_gripper_heights=bottoms,
                                   preparation_binding=action.get("preparation_binding"))
                    if len(json.dumps(preview).encode()) > 56000:
                        raise ValueError("Preparation preview exceeds its bounded payload")
                    result = dict(planner="sdk", model_id=model.id, start=start.tolist(),
                                  target=path[-1].tolist(), duration=(len(path)-1)/RATE,
                                  rate=RATE, path=path.tolist(),
                                  tip_start=[x.tolist() for x in model.tips(start)],
                                  tip_target=[x.tolist() for x in model.tips(path[-1])],
                                  boundary_adjustments=normalization["boundary_adjustments"],
                                  preparation_profile=kind, digest=digest,
                                  request_id=action.get("request_id"), preparation_preview=preview,
                                  preparation_binding=action.get("preparation_binding"))
                    accepted.append(((bounds["forward"], bounds["width"], bounds["rear"],
                                      result["duration"]), result))
                except ValueError as error:
                    record(error)
            if accepted or fully_checked >= 8:
                break
    except TimeoutError as error:
        record(error)
    if accepted:
        return min(accepted, key=lambda item: item[0])[1]
    summary = "; ".join(f"{count}× {details[key]}" for key, count in counts.most_common(3))
    raise ValueError("No validated compact preparation route. "
                     + (summary or "Confirmed corridor or geometry constraints reject all candidates."))



