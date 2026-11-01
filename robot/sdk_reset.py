"""Read-only SDK rest target/configuration and unchanged playback guards."""
import math
import json
import os
from pathlib import Path
import numpy as np
from arm_model import RATE,vector
_vr_rest_baseline = None

def configured_rest_pose(simulate):
    # Defaults match VRTeleopConfig, joint order left then right, no grippers.
    left = np.deg2rad([-9, 0, 0, 18, 0, 0, -9])
    right = -left
    threshold = 6.0
    if not simulate:
        from almond_axol.teleop.config import VRTeleopConfig
        config = VRTeleopConfig()
        saved = Path(os.environ.get("ALMOND_HOME", str(Path.home()/".almond"))) / "settings.json"
        settings = json.loads(saved.read_text())
        teleop = settings.get("teleop", {})
        if not isinstance(teleop, dict):
            raise ValueError("Invalid saved teleoperation settings")
        left = vector(teleop.get("rest_pose_left", config.rest_pose_left.tolist()), 7)
        right = vector(teleop.get("rest_pose_right", config.rest_pose_right.tolist()), 7)
        threshold = teleop.get("reset_torque_threshold", config.reset_torque_threshold)
        if type(threshold) not in (int, float) or not math.isfinite(threshold):
            raise ValueError("Invalid reset contact threshold")
        # Reset recovery never disables the contact guard, even if teleop does.
        if threshold <= 0:
            threshold = 6.0
    return np.concatenate((left, right)).astype(float), threshold

def vr_rest_baseline(simulate):
    # Use the installed teleop worker's startup settling, without motor ownership.
    if simulate:
        return configured_rest_pose(True)
    global _vr_rest_baseline
    if _vr_rest_baseline is None:
        from almond_axol.settings import load_store, shared_config
        from almond_axol.teleop.config import VRTeleopConfig
        from almond_axol.kinematics import KinematicsConfig, KinematicsSolver
        from almond_axol.teleop.worker import IKWorker
        store = load_store()
        config = shared_config(VRTeleopConfig, "teleop", "teleop", store=store)
        kinematics = shared_config(KinematicsConfig, "teleop", "kinematics", store=store)
        # Reuse the SDK method with only its numerical dependencies. Do not
        # construct VRTeleop, record data, open CAN, or enable any motors.
        worker = IKWorker.__new__(IKWorker)
        worker._config = config
        worker._solver = KinematicsSolver(kinematics)
        worker._use_elbow = kinematics.elbow_weight > 0
        worker._rest_pose_left = vector(config.rest_pose_left.tolist(), 7).astype(np.float32)
        worker._rest_pose_right = vector(config.rest_pose_right.tolist(), 7).astype(np.float32)
        worker._solver.set_posture_pose(worker.get_rest_q())
        target = vector(worker._settle_rest_pose().tolist(), 14)
        threshold = config.reset_torque_threshold
        if type(threshold) not in (float, int) or not math.isfinite(threshold):
            raise ValueError("Invalid VR reset contact threshold")
        _vr_rest_baseline = (target.copy(), threshold if threshold > 0 else 6.0)
    target, threshold = _vr_rest_baseline
    return target.copy(), threshold

def reset_profile(config):
    return {name: getattr(config, name) for name in
            ("frequency", "teleop_max_vel", "teleop_max_accel", "reset_torque_threshold", "reset_gravity_comp_kd")}

def validate_reset_config(config):
    profile = reset_profile(config)
    if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in profile.values()):
        raise ValueError("Native SDK reset requires finite positive motion/contact settings")
    if config.frequency != RATE:
        raise ValueError("Native SDK reset currently requires the configured 120 Hz control rate")
