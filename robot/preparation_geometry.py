"""Conservative preparation envelopes and measurement references; no route search."""
import itertools
import os
import json
import time
from pathlib import Path
import numpy as np
from arm_model import RATE, rotation, vector
MAX_TOTAL_SECONDS = 600.

# SDK 0.2.37 adds IK primitives to this exact URDF revision. Its joints,
# visual and physical collision meshes match the original calibrated model.
SDK_0237_MODEL_ID = "9372aebf549b8b54e6bdc24646a9b972f0b09507fcde9be1dc86be4dd26e1a0a"
_BASE_MODEL_ID = "9451ddfb18721f2027b77430fcbc8935d4928d989e2faba21741cf7fed792664"


def asset(name, model_id=None):
    path = Path(__file__).with_name(name)
    if not path.exists() and name == "training_ready_pose.json":
        path = Path(__file__).parents[1] / "src/Axol.Client/Assets/training-ready-pose.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    if model_id == SDK_0237_MODEL_ID and data["model_id"] == _BASE_MODEL_ID:
        data["model_id"] = model_id
        if name == "training_ready_pose.json":
            data["table_ready_joints"] = data.get("table_ready_by_model", {}).get(model_id)
            data["table_ready_splayed_joints"] = data.get("table_ready_splayed_by_model", {}).get(model_id)
            data["table_ready_splayed_levels"] = data.get("table_ready_splayed_levels_by_model", {}).get(model_id, [])
    return data

class Envelope:
    def __init__(self, model):
        data = asset("preparation_geometry.json", model.id)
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

def gripper_bottoms(model, envelope, q):
    frames = model.transforms(q)
    return {name: float((corners @ frames[name][:3, :3].T + frames[name][:3, 3])[:, 2].min())
            for name, corners in envelope.boxes
            if name in ("left_gripper", "right_gripper")}


class ReleasedWristClearance:
    """Cross-arm collision proof for an unresolved passive WRIST_3.

    Inputs are seven active joints, six passive joints, and a stopping
    excursion bound at each waypoint that covers every stop trigger until
    the next waypoint. There is no passive wrist angle. This geometry check
    grants no trajectory or motor authority.
    """

    def __init__(self, model, active_side):
        if active_side not in ("left", "right"):
            raise ValueError("Unknown active arm")
        self.model = model
        self.active = active_side
        self.passive = "right" if active_side == "left" else "left"
        self.boxes = dict(Envelope(model).boxes)
        # Include the SDK hulls swept over jaw travel. The nominal gripper
        # box alone misses the outer finger edges when fully open.
        from tip_height import references
        for _, link, points in references(model.id):
            self.boxes[link] = np.concatenate((self.boxes[link], points))
        links = ("s2", "s3", "e1", "e2", "w0", "w1", "w2", "gripper")
        if not all(f"{side}_{link}" in self.boxes for side in ("left", "right") for link in links):
            raise ValueError("Incomplete independent-arm collision geometry")
        self.offset = 0 if active_side == "left" else 7
        self.passive_offset = 7 - self.offset
        # This overestimates the distance from any joint pivot to any box
        # point, even when every inter-link translation points the same way.
        self.reach = (sum(np.linalg.norm(origin[:3, 3]) for _, _, origin, _, _ in model.joints)
                      + max(np.linalg.norm(corners, axis=1).max() for corners in self.boxes.values()))
        wrist = self.passive_offset + 6
        prerequisites = [joint for joint in model.joints if joint[-1] == wrist]
        if (len(prerequisites) != 1
                or prerequisites[0][1] != f"{self.passive}_w2"):
            raise ValueError("Unqualified wrist geometry")
        self.wrist = prerequisites[0]
        descendants = {child for parent, child, _, _, _ in model.joints if parent == self.wrist[1]}
        gripper = f"{self.passive}_gripper"
        if descendants != {gripper} or any(parent == gripper for parent, *_ in model.joints):
            raise ValueError("Unqualified wrist descendants")
        self.distal = {self.wrist[1], gripper}
        self.passive_parts = [self.passive + " wrist/gripper (all angles)", *(
            name for name in self.boxes if name.startswith(self.passive + "_") and name not in self.distal)]

    def _frames(self, active, passive):
        # Skip the unresolved joint and its descendants rather than building
        # a nominal passive posture. The wrist pivot comes from its parent.
        angles = dict(zip(range(self.offset, self.offset + 7), active))
        angles.update(zip(range(self.passive_offset, self.passive_offset + 6), passive))
        result = {"root": np.eye(4)}
        remaining = [joint for joint in self.model.joints if joint[1] not in self.distal]
        while remaining:
            ready = [joint for joint in remaining if joint[0] in result]
            if not ready:
                raise ValueError("Unqualified robot geometry")
            for parent, child, origin, axis, index in ready:
                frame = result[parent] @ origin
                if index is not None:
                    frame[:3, :3] = frame[:3, :3] @ rotation(axis.copy(), angles[index])
                result[child] = frame
            remaining = [joint for joint in remaining if joint[1] not in result]
        return result

    @staticmethod
    def _bounds(frame, corners):
        world = corners @ frame[:3, :3].T + frame[:3, 3]
        return world.min(axis=0), world.max(axis=0)

    def _passive_bounds(self, frames):
        parent, wrist, origin, axis, _ = self.wrist
        pivot = frames[parent] @ origin
        axis = axis / np.linalg.norm(axis)
        direction = pivot[:3, :3] @ axis
        gripper = f"{self.passive}_gripper"
        tool_origin = next(transform for _, child, transform, _, _ in self.model.joints if child == gripper)
        corners = np.concatenate((self.boxes[wrist], self.boxes[gripper] @ tool_origin[:3, :3].T + tool_origin[:3, 3]))
        axial = corners @ axis
        radius = np.linalg.norm(corners - axial[:, None] * axis, axis=1).max()
        radial_extent = radius * np.sqrt(np.maximum(0., 1. - direction ** 2))
        ends = pivot[:3, 3] + axial[[int(axial.argmin()), int(axial.argmax())], None] * direction
        distal = ends.min(axis=0) - radial_extent, ends.max(axis=0) + radial_extent
        proximal = [self._bounds(frames[name], box) for name, box in self.boxes.items()
                    if name.startswith(self.passive + "_") and name not in self.distal]
        return [distal, *proximal]

    def verify(self, active_path, passive_joints, stop_excursions, *, minimum_height=None, table=None):
        path = np.asarray(active_path, dtype=float)
        passive = np.asarray(passive_joints, dtype=float)
        stops = np.asarray(stop_excursions, dtype=float)
        if (path.ndim != 2 or path.shape[1] != 7 or not len(path)
                or passive.shape != (6,) or stops.shape != (len(path),)
                or not all(np.isfinite(values).all() for values in (path, passive, stops))
                or (stops < 0).any()):
            raise ValueError("Invalid independent-arm clearance input")
        changed = np.flatnonzero(np.max(np.abs(path - path[0]), axis=0) > 1e-10)
        if len(changed) > 1 or (not len(changed) and np.any(stops)):
            raise ValueError("Independent clearance requires one joint and its bounded stop")
        limits = self.model.limits[self.offset:self.offset + 7]
        if np.any(path < limits[:, 0]) or np.any(path > limits[:, 1]):
            raise ValueError("Active joint limit exceeded")
        if len(changed):
            joint = changed[0]
            if np.any(path[:, joint] - stops < limits[joint, 0]) or np.any(path[:, joint] + stops > limits[joint, 1]):
                raise ValueError("Stopping excursion exceeds active joint limits")
        passive_limits = self.model.limits[self.passive_offset:self.passive_offset + 6]
        if np.any(passive < passive_limits[:, 0]) or np.any(passive > passive_limits[:, 1]):
            raise ValueError("Released upstream joint limits exceeded")
        if minimum_height is not None and not np.isfinite(minimum_height):
            raise ValueError("Invalid scene minimum height")
        if table is not None:
            from native_actions import workspace
            table = workspace(table)
        obstacles = self._passive_bounds(self._frames(path[0], passive))
        # Account for the existing passive drift budget on all six measured
        # axes and make separation conservative between trajectory samples.
        margin = self.reach * 6 * np.deg2rad(.25) + .030
        for index, active in enumerate(path):
            frames = self._frames(active, passive)
            step = np.abs(path[index + 1] - active).sum() if index + 1 < len(path) else 0.
            stop = max(stops[index:index + 2])
            motion = self.reach * (step + stop)
            for name, corners in self.boxes.items():
                if not name.startswith(self.active + "_"):
                    continue
                low, high = self._bounds(frames[name], corners)
                separation = motion + margin
                if (minimum_height is not None and name in (self.active + "_e2", self.active + "_gripper")
                        and low[2] - motion < minimum_height):
                    raise ValueError(f"Scene height blocks {name} over the trajectory or stopping sweep")
                if (table is not None and high[0] + motion >= table["near"] - .035
                        and low[0] - motion <= table["far"] + .035
                        and high[1] + motion >= table["right"] - .035
                        and low[1] - motion <= table["left"] + .035
                        and low[2] - motion <= table["height"] + .035):
                    raise ValueError(f"Measured table blocks {name} over the trajectory or stopping sweep")
                for obstacle, (other_low, other_high) in zip(self.passive_parts, obstacles, strict=True):
                    if np.all(high + separation >= other_low) and np.all(other_high + separation >= low):
                        raise ValueError(f"No verified clearance between {name} and {obstacle} over the trajectory or stopping sweep")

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


CARRY_POLICY = "forward_fold_v1"

def require_carry_policy(value):
    if value != CARRY_POLICY:
        raise ValueError("Forward-fold carry support required; update matching app and adapters")

def validate_forward_carry(model, q):
    """Independent endpoint acceptance; candidate generation belongs to the app."""
    model.validate_measured(q)
    envelope = Envelope(model)
    frames = model.transforms(q)
    boxes = dict(zip((name for name, _ in envelope.boxes), envelope.boxes_at(q)))
    front = max(boxes[name][:, 0].max() for name in ("base", "s1"))
    tips = model.tips(q)
    for index, (side, sign) in enumerate((("left", 1), ("right", -1))):
        hand = boxes[side + "_gripper"]
        elbow = frames[side + "_e2"][:3, 3]
        wrist = frames[side + "_w0"][:3, 3]
        direction = -frames[side + "_gripper"][:3, 2]
        checks = (
            (hand[:, 0].min() >= front + .02 - 1e-9, "open-gripper envelope must be 20 mm ahead of the torso"),
            (direction[0] >= np.cos(np.pi / 4) - 1e-9, "gripper must point within 45 degrees of robot front (+X)"),
            (wrist[0] - elbow[0] >= .02 - 1e-9, "wrist must be at least 20 mm forward of the elbow"),
            ((sign * hand[:, 1]).min() >= -1e-9, "hand must remain on its own side of the robot"),
            (tips[index][2] >= .67 - 1e-9, "hand tip must reach 0.67 m"),
            (elbow[2] >= .65 - 1e-9, "elbow must reach 0.65 m"))
        for passed, reason in checks:
            if not passed:
                raise ValueError(f"Forward carry: {side} {reason}")


DEFAULT_POSE_POLICY = "compact_defaults_v1"
TABLE_PROFILES = ("preparation_default_table", "preparation_default_table_splayed")
DEFAULT_DESTINATIONS = {
    "vr_ready": "preparation_default_vr",
    "table_ready": TABLE_PROFILES[0],
    "table_ready_splayed": TABLE_PROFILES[1],
}
DEFAULT_PROFILES = tuple(DEFAULT_DESTINATIONS.values())
TABLE_DESTINATIONS = ("table_ready", "table_ready_splayed")

def uses_table_goal(destination):
    return destination == "table_ready_splayed" or (
        destination == "table_ready" and "AXOL_JETSON_PREVIEW" in os.environ)


def default_pose_target(profile, model_id=None):
    if profile == "preparation_default_vr":
        left = np.deg2rad([-9., -5., 0., 18., 0., 0., -9.])
        return np.r_[left, -left]
    if profile in TABLE_PROFILES:
        reference = asset("training_ready_pose.json", model_id)
        if model_id is not None and reference["model_id"] != model_id:
            raise ValueError("Table ready calibration belongs to a different arm model")
        key = "table_ready_splayed_joints" if profile == "preparation_default_table_splayed" else "table_ready_joints"
        calibration = reference.get(key)
        if calibration is None:
            raise ValueError(f"Table ready calibration missing for {profile}. Update the robot adapter and reconnect.")
        return vector(calibration, 14)
    raise ValueError("Unknown default pose")


def scene_default_pose_target(profile, model, action):
    baseline = default_pose_target(profile, model.id)
    if "table_ready_goal_height" not in action:
        return baseline
    from tip_height import MARGIN, height_floor, lows

    tabletop = action["table_ready_goal_height"]
    effective = height_floor(action)
    from pose_scene_override import POLICY as OVERRIDE_POLICY
    bound = (action.get("pose_scene_override_policy") == OVERRIDE_POLICY if effective is None else
             type(tabletop) in (int, float) and (abs(tabletop - effective) <= 1e-9 or abs(tabletop - effective - .008) <= 1e-9))
    on_jetson = "AXOL_JETSON_PREVIEW" in os.environ
    if (profile not in (TABLE_PROFILES if on_jetson else TABLE_PROFILES[1:]) or action.get("operator_direct") is not True
            or type(tabletop) not in (int, float) or not np.isfinite(tabletop) or not -1. < tabletop < 2.
            or not bound):
        raise ValueError("Invalid tabletop binding for splayed Table ready")

    calibration = asset("training_ready_pose.json", model.id)
    if on_jetson:
        from tip_height import arm_surface_lows
        minimum = tabletop + MARGIN + .015
        levels = calibration["table_ready_full_arm_levels"][model.id][profile]
        for candidate in [baseline] + [vector(level, 14) for level in levels]:
            model.validate(candidate)
            if min(z for _, z in arm_surface_lows(model, model.transforms(candidate))) >= minimum:
                return candidate
        raise ValueError(f"No Table Ready posture clears {minimum:.3f} m across both arms with settling reserve.")

    levels = calibration.get("table_ready_splayed_levels", [])
    if not isinstance(levels, list) or len(levels) > 12:
        raise ValueError("Invalid splayed Table ready calibrations")
    minimum = tabletop + MARGIN + .015
    for candidate in [baseline] + [vector(level, 14) for level in levels]:
        if min(z for _, z in lows(model, model.transforms(candidate))) >= minimum:
            return candidate
    raise ValueError(f"No calibrated splayed Table ready posture clears {minimum:.3f} m with settling reserve.")
