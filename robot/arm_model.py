"""Shared URDF model, finite input checks and unchanged arm limits; no planning."""
from __future__ import annotations
import hashlib
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np
RATE = 120
JOINTS = ("shoulder_1", "shoulder_2", "shoulder_3", "elbow", "wrist_1", "wrist_2", "wrist_3")
SUFFIXES = ("s1_0", "s2_0", "s3_0", "e1_0", "e2_0", "w1_0", "w2_0")
MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED = .1, .2, .02
MAX_FRAMES = 18000
# Encoder allowance only; commanded joint limits are never expanded.
MEASURED_LIMIT_TOLERANCE = math.radians(.2)

def vector(value, count):
    if not isinstance(value, list) or len(value) != count:
        raise ValueError(f"Expected {count} values")
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError("Finite numbers required")
    return np.asarray(value, dtype=float)

def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)

class Model:
    def __init__(self, path=None):
        path = Path(path or Path(__file__).with_name("axol_arms.urdf"))
        self.path = path.resolve()
        self.id = hashlib.sha256(path.read_bytes()).hexdigest()
        tree = ET.parse(path).getroot()
        self.names = [f"{side}_{name}" for side in ("left", "right") for name in JOINTS]
        actuated = [f"{side}_{name}" for side in ("left", "right") for name in SUFFIXES]
        self.joints = []
        limits = {}
        for joint in tree.findall("joint"):
            origin = joint.find("origin")
            xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ") if origin is not None else np.zeros(3)
            rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ") if origin is not None else np.zeros(3)
            transform = np.eye(4)
            transform[:3, :3] = rotation([0, 0, 1], rpy[2]) @ rotation([0, 1, 0], rpy[1]) @ rotation([1, 0, 0], rpy[0])
            transform[:3, 3] = xyz
            index = actuated.index(joint.get("name")) if joint.get("name") in actuated else None
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            self.joints.append((joint.find("parent").get("link"), joint.find("child").get("link"), transform, axis, index))
            if index is not None:
                limits[index] = (float(joint.find("limit").get("lower")), float(joint.find("limit").get("upper")))
        if len(limits) != 14:
            raise ValueError("Unexpected Axol joint layout")
        self.limits = np.asarray([limits[index] for index in range(14)])

    def transforms(self, q):
        result = {"root": np.eye(4)}
        pending = list(self.joints)
        while pending:
            ready = [joint for joint in pending if joint[0] in result]
            if not ready:
                raise ValueError("Invalid URDF tree")
            for parent, child, origin, axis, index in ready:
                turn = np.eye(4)
                if index is not None:
                    turn[:3, :3] = rotation(axis, q[index])
                result[child] = result[parent] @ origin @ turn
                pending.remove(next(item for item in pending if item[1] == child))
        return result

    def tips(self, q):
        frames = self.transforms(q)
        return [(frames[f"{side}_gripper"] @ np.array([0, 0, -.145, 1]))[:3] for side in ("left", "right")]

    def validate_vector(self, q):
        if q.shape != (14,) or not np.all(np.isfinite(q)):
            raise ValueError("Invalid joint vector")

    def _validate_limits(self, q, tolerance):
        self.validate_vector(q)
        invalid = np.flatnonzero((q < self.limits[:, 0] - tolerance) | (q > self.limits[:, 1] + tolerance))
        if invalid.size:
            details = "; ".join(
                f"{self.names[index]} {math.degrees(q[index]):.3f} degrees "
                f"(allowed {math.degrees(self.limits[index, 0]):.1f} to {math.degrees(self.limits[index, 1]):.1f})"
                for index in invalid)
            raise ValueError("Joint limit exceeded: " + details)

    def validate(self, q):
        self._validate_limits(q, 1e-5)

    def validate_measured(self, q):
        self._validate_limits(q, MEASURED_LIMIT_TOLERANCE)

    def planning_pose(self, q, source):
        self.validate_measured(q)
        bounded = np.clip(q, self.limits[:, 0], self.limits[:, 1])
        adjustments = [
            {"joint": self.names[index], "source": source,
             "measured_deg": math.degrees(q[index]), "planned_deg": math.degrees(bounded[index])}
            for index in np.flatnonzero(bounded != q)]
        return bounded, adjustments

    def cross_arm_clearance(self, q):
        # Conservative swept centerlines supplement the SDK's torso-only model.
        frames = self.transforms(q)
        chains = []
        for side in ("left", "right"):
            points = [frames[f"{side}_{name}"][:3, 3] for name in ("s2", "s3", "e1", "e2", "w0", "w1", "w2", "gripper")]
            points.append((frames[f"{side}_gripper"] @ np.array([0, 0, -.145, 1]))[:3])
            samples = [a + (b - a) * t for a, b in zip(points, points[1:]) for t in np.linspace(0, 1, 12)]
            chains.append(np.asarray(samples))
        distance = np.linalg.norm(chains[0][:, None] - chains[1][None, :], axis=2).min()
        # 35 mm radius per arm and 30 mm sampling allowance; external obstacles
        # and actual link meshes still require a separate environment model.
        if distance < .100:
            raise ValueError("Conservative cross-arm clearance violated")
