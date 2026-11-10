"""Versioned Cartesian action algebra shared by training and serving.

This module has no torch, camera, SDK, IK or robot-transport dependency.
Rotation columns 0 and 1 are concatenated, never flattened row-major.
"""
import hashlib
import json
import numpy as np

CONTRACT = "axol_cartesian_tools_v1"
JOINT_CONTRACT = "axol_joint_positions_v1"
CHANNELS = 20
STEPS = 32
FPS = 15
TOOLS = ("left_gripper", "right_gripper")


def finite(value, width):
    array = np.asarray(value, dtype=np.float64)
    if array.shape[-1:] != (width,) or not np.isfinite(array).all():
        raise ValueError(f"Expected finite rows with {width} channels")
    return array


def rotation6d(rotation):
    rotation = np.asarray(rotation, dtype=np.float64)
    return np.concatenate((rotation[..., :, 0], rotation[..., :, 1]), axis=-1)


def matrix6d(value):
    value = finite(value, 6)
    x, y = value[..., :3], value[..., 3:]
    nx = np.linalg.norm(x, axis=-1, keepdims=True)
    if np.any(nx < 1e-8):
        raise ValueError("Degenerate first rotation column")
    x = x / nx
    y = y - np.sum(x * y, axis=-1, keepdims=True) * x
    ny = np.linalg.norm(y, axis=-1, keepdims=True)
    if np.any(ny < 1e-8):
        raise ValueError("Degenerate second rotation column")
    y = y / ny
    return np.stack((x, y, np.cross(x, y)), axis=-1)


def pack(poses, jaws):
    """Transforms (..., 2, 4, 4) and jaws (..., 2) -> left then right 20D."""
    poses, jaws = np.asarray(poses), np.asarray(jaws)
    if poses.shape[-3:] != (2, 4, 4) or jaws.shape != poses.shape[:-3] + (2,):
        raise ValueError("Expected two tool transforms and two jaw openings")
    values = [np.concatenate((poses[..., side, :3, 3],
                              rotation6d(poses[..., side, :3, :3]),
                              jaws[..., side, None]), axis=-1) for side in range(2)]
    return finite(np.concatenate(values, axis=-1), CHANNELS)


def unpack(rows):
    rows = finite(rows, CHANNELS)
    result = np.broadcast_to(np.eye(4), rows.shape[:-1] + (2, 4, 4)).copy()
    for side in range(2):
        offset = side * 10
        result[..., side, :3, 3] = rows[..., offset:offset + 3]
        result[..., side, :3, :3] = matrix6d(rows[..., offset + 3:offset + 9])
    return result, rows[..., [9, 19]].copy()


def inverse(poses):
    result = np.broadcast_to(np.eye(4), np.shape(poses)).copy()
    result[..., :3, :3] = np.swapaxes(poses[..., :3, :3], -1, -2)
    result[..., :3, 3] = -np.einsum("...ij,...j->...i", result[..., :3, :3], poses[..., :3, 3])
    return result


def relative(anchor, targets):
    """All targets use the SAME measured observation anchor, not row-to-row deltas."""
    observed, _ = unpack(anchor)
    desired, jaws = unpack(targets)
    return pack(inverse(observed) @ desired, jaws)


def absolute(anchor, targets):
    observed, _ = unpack(anchor)
    desired, jaws = unpack(targets)
    return pack(observed @ desired, jaws)


def normalize(rows, stats):
    values = finite(rows, len(stats["mean"]))
    scale = np.asarray(stats["scale"], dtype=np.float64)
    mean = np.asarray(stats["mean"], dtype=np.float64)
    if (scale.shape != mean.shape or scale.ndim != 1 or not np.isfinite(scale).all()
            or np.any(scale <= 0) or not np.isfinite(mean).all()):
        raise ValueError("Invalid normalization")
    return (values - mean) / scale


def denormalize(rows, stats):
    values = finite(rows, len(stats["mean"]))
    # Validate the statistics through the same path used for conditioning.
    normalize(np.zeros_like(values), stats)
    return values * np.asarray(stats["scale"]) + np.asarray(stats["mean"])


def identity(payload):
    return hashlib.sha256(json.dumps(payload, sort_keys=True, separators=(",", ":"),
                                    allow_nan=False).encode()).hexdigest()


def joint_contract(cartesian):
    """Matched control uses its own train-only native-joint normalization."""
    value = {key: item for key, item in cartesian.items() if key != "contract_id"}
    value.update(representation=JOINT_CONTRACT, raw_action_dim=16,
                 action_frame="native_absolute", state_frame="native_absolute",
                 rotation="native_joint_radians",
                 normalization={key: cartesian["normalization"]["joint_" + key]
                                for key in ("state", "action")})
    return {**value, "contract_id": identity(value)}


def load_contract(path):
    from pathlib import Path
    value = json.loads(Path(path).read_text())
    digest = value.pop("contract_id", None)
    if identity(value) != digest:
        raise ValueError("Cartesian contract hash mismatch")
    cartesian = value.get("representation") == CONTRACT
    joint = value.get("representation") == JOINT_CONTRACT
    width = CHANNELS if cartesian else 16
    if (not (cartesian or joint) or value.get("raw_action_dim") != width
            or value.get("action_chunk_size") != STEPS or value.get("fps") != FPS
            or value.get("tool_frames") != list(TOOLS)
            or value.get("action_frame") != ("observation_tool_anchored" if cartesian else "native_absolute")
            or value.get("rotation") != ("rot6d_columns" if cartesian else "native_joint_radians")
            or value.get("state_frame") != ("robot_root_absolute" if cartesian else "native_absolute")
            or value.get("root_frame") != "root"
            or value.get("position_unit") != "metre"
            or value.get("gripper") != "0_closed_1_open"
            or value.get("domain_id") != 33
            or value.get("action_start_offset_seconds") != 0.
            or len(value.get("geometry", {}).get("model_id", "")) != 64):
        raise ValueError("Unsupported Cartesian action contract")
    for key in ("state", "action"):
        if len(value["normalization"][key]["mean"]) != width:
            raise ValueError("Normalization width differs from action contract")
        normalize(np.zeros(width), value["normalization"][key])
    return {**value, "contract_id": digest}
