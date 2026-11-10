"""Deterministic batched URDF FK for label conversion, with no IK or clipping."""
from pathlib import Path
import hashlib
import xml.etree.ElementTree as ET
import numpy as np

JOINTS = tuple(f"{side}_{name}_0" for side in ("left", "right")
               for name in ("s1", "s2", "s3", "e1", "e2", "w1", "w2"))
NATIVE = tuple(f"{side}_{name}.pos" for side in ("left", "right")
               for name in ("shoulder_1", "shoulder_2", "shoulder_3", "elbow",
                            "wrist_1", "wrist_2", "wrist_3", "gripper"))
SLOTS = tuple(range(7)) + tuple(range(8, 15))


def axis_rotation(axis, angle):
    axis = np.asarray(axis, dtype=np.float64)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    angle = np.asarray(angle)
    sine, cosine = np.sin(angle)[..., None, None], np.cos(angle)[..., None, None]
    return cosine * np.eye(3) + (1 - cosine) * np.outer(axis, axis) + sine * skew


def origin(element):
    result = np.eye(4)
    if element is not None:
        roll, pitch, yaw = map(float, element.get("rpy", "0 0 0").split())
        result[:3, :3] = (axis_rotation([0, 0, 1], yaw) @ axis_rotation([0, 1, 0], pitch)
                          @ axis_rotation([1, 0, 0], roll))
        result[:3, 3] = list(map(float, element.get("xyz", "0 0 0").split()))
    return result


class ForwardKinematics:
    def __init__(self, urdf):
        self.bytes = Path(urdf).read_bytes()
        self.sha256 = hashlib.sha256(self.bytes).hexdigest()
        tree = ET.fromstring(self.bytes)
        edges = {}
        for joint in tree.findall("joint"):
            axis = joint.find("axis")
            edges[joint.find("child").get("link")] = (
                joint.find("parent").get("link"), joint.get("name"), joint.get("type"),
                origin(joint.find("origin")),
                list(map(float, axis.get("xyz").split())) if axis is not None else [0, 0, 1])
        self.chains = []
        for side in ("left", "right"):
            name, chain, seen = side + "_gripper", [], set()
            while name in edges:
                if name in seen:
                    raise ValueError("Cyclic robot model")
                seen.add(name)
                edge = edges[name]
                chain.append(edge)
                name = edge[0]
            if name != "root":
                raise ValueError("Tool frame must descend from the FLU robot root")
            ordered = list(reversed(chain))
            moving = [edge[1] for edge in ordered if edge[2] != "fixed"]
            if moving != [joint for joint in JOINTS if joint.startswith(side + "_")]:
                raise ValueError(f"Unexpected {side} joint mapping: {moving}")
            self.chains.append(ordered)

    def poses(self, native):
        native = np.asarray(native, dtype=np.float64)
        if native.shape[-1:] != (16,) or not np.isfinite(native).all():
            raise ValueError("Expected 16 finite recorded native values")
        q = dict(zip(JOINTS, np.moveaxis(native[..., SLOTS], -1, 0)))
        outputs = []
        for chain in self.chains:
            pose = np.broadcast_to(np.eye(4), native.shape[:-1] + (4, 4)).copy()
            for _, name, kind, transform, axis in chain:
                pose = pose @ transform
                if kind != "fixed":
                    if kind not in ("revolute", "continuous"):
                        raise ValueError("Unsupported recording joint type")
                    joint = np.broadcast_to(np.eye(4), pose.shape).copy()
                    joint[..., :3, :3] = axis_rotation(axis, q[name])
                    pose = pose @ joint
            outputs.append(pose)
        return np.stack(outputs, axis=-3)
