"""Conservative preparation envelopes and measurement references; no route search."""
import itertools
import json
import time
from pathlib import Path
import numpy as np
from arm_model import RATE, vector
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
    if (profile != DEFAULT_DESTINATIONS["table_ready_splayed"] or action.get("operator_direct") is not True
            or type(tabletop) not in (int, float) or not np.isfinite(tabletop) or not -1. < tabletop < 2.
            or not bound):
        raise ValueError("Invalid tabletop binding for splayed Table ready")

    levels = asset("training_ready_pose.json", model.id).get("table_ready_splayed_levels", [])
    if not isinstance(levels, list) or len(levels) > 12:
        raise ValueError("Invalid splayed Table ready calibrations")
    minimum = tabletop + MARGIN + .015
    for candidate in [baseline] + [vector(level, 14) for level in levels]:
        if min(z for _, z in lows(model, model.transforms(candidate))) >= minimum:
            return candidate
    raise ValueError(f"No calibrated splayed Table ready posture clears {minimum:.3f} m with settling reserve.")
