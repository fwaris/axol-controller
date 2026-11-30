"""Explicit, same-boot reference recovery for one stationary SDK 0.2.43 wrist.

No motor writes. Normal SDK resolution runs first. The optional root-owned
reference is operator commissioned outside the app; no inference can create it.
"""
from __future__ import annotations

import asyncio
from dataclasses import dataclass
import hashlib
import inspect
import json
import math
import os
from pathlib import Path
import stat
import time
import uuid

REFERENCE_PATH = Path("/var/lib/axol-controller/wrist-startup-reference.json")
POLICY = "stationary_right_wrist_reference_v1"
SDK_VERSION = "0.2.43"
RESOLVER_SHA256 = "c3ccb36d0092b0ff7b98b75c0b28a075db3e8ea1e9ea5ab12de3b51ec4b207b9"
MATCH_RADIANS = math.radians(.25)
STATIONARY_RADIANS = math.radians(.10)
OFFSETS = (math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2)


@dataclass(frozen=True)
class Reference:
    observation_id: str
    expected: tuple[float, ...]


@dataclass(frozen=True)
class Sample:
    began: float
    ended: float
    raw: tuple[float, ...]
    healthy: tuple[bool, ...]


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def read_reference(path):
    descriptor = os.open(path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0))
    with os.fdopen(descriptor, "r", encoding="utf-8") as stream:
        info = os.fstat(stream.fileno())
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != 0
                or info.st_mode & 0o077 or info.st_size > 8192 or info.st_nlink != 1):
            raise ValueError("Wrist reference must be a private root-owned regular file")
        return json.load(stream)


def validate_reference(record, identity, model_id, now):
    if not isinstance(record, dict) or type(record.get("version")) is not int or record["version"] != 1 or record.get("policy") != POLICY:
        raise ValueError("Unsupported wrist reference policy")
    if record.get("confirmed_no_motor_changes") is not True:
        raise ValueError("Wrist reference requires confirmed unchanged motor zeroing and identity")
    installed_sdk = identity.get("sdk_version")
    if not installed_sdk or record.get("sdk_version") != installed_sdk:
        raise ValueError(
            f"Wrist reference identity mismatch: sdk_version "
            f"(recorded {record.get('sdk_version')!r}, installed {installed_sdk!r})"
        )
    for key in ("resolver_sha256", "boot_id", "hub_serial"):
        if not identity.get(key) or record.get(key) != identity[key]:
            raise ValueError("Wrist reference identity mismatch: " + key)
    if identity["sdk_version"] != SDK_VERSION or identity["resolver_sha256"] != RESOLVER_SHA256:
        raise ValueError("Installed SDK wrist resolver is not qualified for reference import")
    if not model_id or record.get("model_id") != model_id:
        raise ValueError("Wrist reference robot geometry mismatch")
    created, expires, captured = (record.get(k) for k in ("created", "expires", "captured"))
    if (not all(_number(x) for x in (created, expires, captured, now))
            or not 0 <= captured <= created <= now < expires or expires - created > 21600):
        raise ValueError("Wrist reference expired or has invalid monotonic timestamps")
    source_hash = record.get("source_sha256", "")
    if not isinstance(source_hash, str) or len(source_hash) != 64 or any(c not in "0123456789abcdef" for c in source_hash):
        raise ValueError("Missing wrist reference source digest")
    observation = str(uuid.UUID(record.get("observation_id", "")))
    values = record.get("expected_wrist_joints")
    if (not isinstance(values, list) or len(values) != 4
            or not all(_number(x) and -math.pi / 2 <= x <= math.pi / 2 for x in values)):
        raise ValueError("Invalid recorded wrist joint angles")
    return Reference(observation, tuple(values))


def validate_samples(reference, samples, now):
    if len(samples) != 3:
        raise ValueError("Three fresh wrist samples are required")
    for sample in samples:
        if (len(sample.raw) != 4 or len(sample.healthy) != 4
                or not all(x is True for x in sample.healthy)
                or not all(_number(x) for x in (*sample.raw, sample.began, sample.ended))
                or not sample.began <= sample.ended <= now or sample.ended - sample.began > .1):
            raise ValueError("Wrist reference needs fresh, healthy holding feedback")
        for raw, offset, previous in zip(sample.raw, OFFSETS, reference.expected):
            angle = raw + offset
            if not -math.pi / 2 <= angle <= math.pi / 2 or abs(angle - previous) > MATCH_RADIANS:
                raise ValueError("Current wrist posture does not match the approved reference")
    if (any(b.began < a.ended for a, b in zip(samples, samples[1:]))
            or samples[-1].began - samples[0].ended < .05
            or now - samples[-1].ended > .1):
        raise ValueError("Wrist sampling order, interval or freshness is invalid")
    for index in range(4):
        values = [sample.raw[index] for sample in samples]
        if max(values) - min(values) > STATIONARY_RADIANS:
            raise ValueError("Wrist moved while validating the reference")
    raw = samples[-1].raw[-1]
    if not math.radians(165) < raw <= math.pi:
        raise ValueError("Reference import is restricted to the qualified right wrist far-stop ambiguity")
    alternative = raw - 2 * math.pi + math.pi / 2
    if abs(alternative - reference.expected[-1]) < math.radians(175):
        raise ValueError("Recorded posture does not uniquely distinguish the wrapped reference")
    return OFFSETS[-1]


def sdk_identity(resolver):
    import importlib.metadata
    from almond_axol.robot.config import hub_serial
    return dict(sdk_version=importlib.metadata.version("almond-axol"),
                resolver_sha256=hashlib.sha256(inspect.getsource(resolver).encode()).hexdigest(),
                boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(), hub_serial=hub_serial())


async def restore(robot, model, path=REFERENCE_PATH):
    if not path.exists():
        return None
    from almond_axol.constants import ARM_JOINTS, Joint
    from almond_axol.motor import MotorError, MotorStatus
    from almond_axol.robot.axol import end_stop_offset_from_position
    return await _restore(robot, model, Joint.WRIST_2, Joint.WRIST_3, set(ARM_JOINTS),
                          MotorError, MotorStatus.OK, end_stop_offset_from_position,
                          lambda: read_reference(path), lambda: sdk_identity(end_stop_offset_from_position))


async def _restore(robot, model, wrist_2, wrist_3, arm_joints, motor_error, healthy_status,
                   resolver, load, identity, clock=time.monotonic, sleep=asyncio.sleep):
    # Let every unaffected joint retain the SDK's own bring-up gates.
    await robot.left.resolve_joint_offsets()
    await robot.right.resolve_joint_offsets(arm_joints - {wrist_3})
    try:
        await robot.right.resolve_joint_offsets({wrist_3})
        return None
    except motor_error as error:
        try:
            record = load()
            reference = validate_reference(record, identity(), model.id, clock())
        except ValueError as rejection:
            raise ValueError(f"{rejection}. Native right WRIST_3 startup: {error}") from rejection
    arm = robot.right
    if (arm._unresolved_offsets != {wrist_3} or len(arm._joint_offsets) != 8
            or not math.isnan(arm._joint_offsets[6]) or getattr(robot, "_armed", False)):
        raise ValueError("SDK wrist reference state changed or the realtime core owns the bus")
    motors = tuple(a.motors[j] for a in (robot.left, robot.right) for j in (wrist_2, wrist_3))
    for motor, motor_id in zip(motors, (6, 7, 6, 7)):
        driver = motor._driver
        if (driver.MOTOR_TYPE != "damiao" or driver._motor_id != motor_id
                or driver._feedback_id != motor_id + 16):
            raise ValueError("Unexpected wrist driver")
        await driver._read_limits()  # Register reads only; never enable/attach/clear faults.
        if not math.isclose(driver._p_max, 12.5, abs_tol=1e-9):
            raise ValueError("Wrist encoder scale differs from the approved reference")
    samples = []
    for index in range(3):
        if index:
            await sleep(.05)
        began = clock()
        positions = tuple(await asyncio.gather(*(motor.get_position() for motor in motors)))
        samples.append(Sample(began, clock(), positions,
                              tuple(motor._driver.last_status == healthy_status for motor in motors)))
    now = clock()
    reference = validate_reference(record, identity(), model.id, now)
    offset = validate_samples(reference, samples, now)
    try:
        resolver(wrist_3, samples[-1].raw[-1])
    except motor_error:
        pass
    else:
        raise ValueError("SDK no longer reports the qualified ambiguity; reconnect normally")
    # Exact calibrated ±90-degree reference, not an invented encoder zero.
    # Mutation is private to this new, disarmed SDK instance; nothing goes to CAN.
    arm._joint_offsets[6] = offset
    arm._unresolved_offsets.remove(wrist_3)
    try:
        left, right = await robot.get_positions()
        if left is None or right is None:
            raise ValueError("Both arms must provide fresh feedback after wrist reference import")
        q = [float(x) for x in (*left[:7], *right[:7])]
        import numpy as np
        model.validate_measured(np.asarray(q, dtype=float))
        final_wrists = tuple(float(x) for x in (left[5], left[6], right[5], right[6]))
        if (any(motor._driver.last_status != healthy_status for motor in motors)
                or any(abs(x - y) > MATCH_RADIANS for x, y in zip(final_wrists, reference.expected))):
            raise ValueError("Wrist status or posture changed during reference import")
        final_raw = float(right[6]) - offset
        if abs(final_raw - samples[-1].raw[-1]) > STATIONARY_RADIANS or clock() - now > .1:
            raise ValueError("Wrist changed or feedback delayed during reference import")
    except BaseException:
        arm._joint_offsets[6] = math.nan
        arm._unresolved_offsets.add(wrist_3)
        raise
    return dict(policy=POLICY, observation_id=reference.observation_id,
                raw_degrees=math.degrees(final_raw), joint_degrees=math.degrees(float(right[6])),
                previous_difference_degrees=math.degrees(float(right[6]) - reference.expected[-1]),
                motor_writes=0)
