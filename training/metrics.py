"""Held-out tool-space error metrics, independent of IK and robot execution."""
import numpy as np
from policy.cartesian_contract import unpack


def tool_errors(predicted, expected):
    predicted, expected = np.asarray(predicted), np.asarray(expected)
    if predicted.shape != expected.shape or predicted.ndim < 2 or predicted.shape[-1] != 20:
        raise ValueError("Compare matching batches of twenty-channel tool actions")
    actual_pose, actual_jaw = unpack(predicted)
    target_pose, target_jaw = unpack(expected)
    position = np.linalg.norm(actual_pose[..., :3, 3] - target_pose[..., :3, 3], axis=-1)
    difference = np.swapaxes(target_pose[..., :3, :3], -1, -2) @ actual_pose[..., :3, :3]
    cosine = (np.trace(difference, axis1=-2, axis2=-1) - 1.) / 2.
    # Clamp roundoff only in the acos argument, never predictions or labels.
    angle = np.arccos(np.clip(cosine, -1., 1.)) * 180. / np.pi
    return {"position_m": position, "orientation_deg": angle,
            "jaw_absolute_error": np.abs(actual_jaw - target_jaw)}


def summarize(predicted, expected):
    errors = tool_errors(predicted, expected)
    return {name: {side: {"mean": float(values[..., index].mean()),
                         "p95": float(np.quantile(values[..., index], .95)),
                         "max": float(values[..., index].max())}
                   for index, side in enumerate(("left", "right"))}
            for name, values in errors.items()}
