"""Compare timing on the recorded clear-scene VR Ready to splayed Table Ready route."""

import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
import ruckig
import toppra as ta
from scipy.ndimage import uniform_filter1d

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from arm_model import Model
from preparation_kinematics import all_tips, transforms, tips, cross_arm_distances
from native_actions import LINKS
import app_motion_bridge as wire

HZ = 120
ACC = 0.05
JERK = 0.05  # common experimental limit in rad/s^3
TIP = 0.01


def segment(model, a, b, elbow, mode):
    delta = b - a
    limits = np.full(14, 0.05)
    limits[[3, 10]] = elbow
    speed = 1 / max(abs(delta) / limits)
    accel = ACC / max(abs(delta))
    jerk = JERK / max(abs(delta))
    grid = np.linspace(0, 1, 513)
    hands = all_tips(model, a + grid[:, None] * delta)
    slope = np.linalg.norm(np.gradient(hands, grid, axis=0), axis=2).max(axis=1)
    caps = np.minimum(speed, TIP / np.maximum(slope, 1e-10))
    if mode == "quintic":
        duration = max(1.0, 1.875 / speed, math.sqrt(6 / accel))
        for _ in range(12):
            ticks = math.ceil(duration * HZ)
            x = np.linspace(0, 1, ticks + 1)
            phase = x**3 * (10 + x * (-15 + 6 * x))
            if ticks > 150 * HZ:
                break
            trial = a + phase[:, None] * delta
            v = np.diff(trial, axis=0) * HZ
            acc = np.diff(np.pad(v, ((1, 1), (0, 0))), axis=0) * HZ
            tip_speed = (
                np.linalg.norm(np.diff(all_tips(model, trial), axis=0), axis=2).max()
                * HZ
            )
            stretch = max(
                1.0,
                (abs(v) / limits).max(),
                math.sqrt(abs(acc).max() / ACC),
                tip_speed / TIP,
            )
            if stretch <= 1.00001:
                break
            duration = ticks / HZ * stretch * 1.1
        else:
            raise ValueError("Quintic did not converge")
    elif mode == "ruckig":
        inp = ruckig.InputParameter(1)
        inp.current_position, inp.target_position = [0.0], [1.0]
        inp.current_velocity = inp.target_velocity = [0.0]
        inp.current_acceleration = inp.target_acceleration = [0.0]
        inp.max_velocity, inp.max_acceleration, inp.max_jerk = (
            [min(caps)],
            [accel],
            [jerk],
        )
        traj = ruckig.Trajectory(1)
        result = ruckig.Ruckig(1, 1 / HZ).calculate(inp, traj)
        if int(result) < 0:
            raise ValueError(str(result))
        times = np.linspace(0, traj.duration, math.ceil(traj.duration * HZ) + 1)
        phase = np.array([traj.at_time(t)[0][0] for t in times])
    else:

        def vlim(s):
            cap = np.interp(s, grid, caps)
            return np.array([[-cap, cap]])

        path = ta.SplineInterpolator([0.0, 1.0], [[0.0], [1.0]])
        alg = ta.algorithm.TOPPRA(
            [
                ta.constraint.JointVelocityConstraintVarying(vlim),
                ta.constraint.JointAccelerationConstraint([[-accel, accel]]),
            ],
            path,
            gridpoints=grid,
            solver_wrapper="seidel",
            parametrizer="ParametrizeConstAccel",
        )
        traj = alg.compute_trajectory(0.0, 0.0)
        if traj is None:
            raise ValueError("Infeasible time scaling")
        phase = traj(
            np.linspace(0, traj.duration, math.ceil(traj.duration * HZ) + 1)
        ).reshape(-1)
        if mode.startswith("toppra-smooth"):
            # Rest extension preserves endpoints. A box of width 2A/J bounds changes of acceleration.
            window = 2 * math.ceil(ACC / JERK * HZ) + 1

            def smooth(half):
                return uniform_filter1d(
                    np.pad(phase, half + 1, mode="edge"), 2 * half + 1, mode="nearest"
                )

            half = window // 2
            if mode == "toppra-smooth-tuned":
                lo, hi = 0, half
                while lo < hi:
                    mid = (lo + hi) // 2
                    trial = smooth(mid)
                    trial[[0, -1]] = [0.0, 1.0]
                    measured = (
                        np.max(np.abs(np.diff(np.pad(trial, 3, mode="edge"), n=3)))
                        * HZ**3
                        * max(abs(delta))
                    )
                    if measured <= JERK:
                        hi = mid
                    else:
                        lo = mid + 1
                half = hi
            phase = smooth(half)
    rows = a + phase[:, None] * delta
    rows[0], rows[-1] = a, b
    return rows


def schedule(model, points, speed, mode):
    parts, ends = [], []

    def append(a, b):
        rows = segment(model, a, b, speed, mode)
        if len(rows) - 1 > 150 * HZ:
            middle = (a + b) / 2
            append(a, middle)
            append(middle, b)
        else:
            parts.append(rows if not parts else rows[1:])
            ends.append(round((ends[-1] if ends else 0) * HZ + len(rows) - 1) / HZ)

    for a, b in zip(points, points[1:]):
        if not np.array_equal(a, b):
            append(a, b)
    return np.vstack(parts), ends


def score(model, rows, ends, speed):
    peaks = np.zeros(4)
    start = 0
    for end in ends:
        stop = round(end * HZ)
        rest = np.pad(rows[start : stop + 1], ((3, 3), (0, 0)), mode="edge")
        vel = np.diff(rest, axis=0) * HZ
        acc = np.diff(vel, axis=0) * HZ
        jerk = np.diff(acc, axis=0) * HZ
        peaks = np.maximum(
            peaks,
            [
                abs(vel[:, [3, 10]]).max(),
                abs(vel).max(),
                abs(acc).max(),
                abs(jerk).max(),
            ],
        )
        start = stop
    dist, hand_speed, previous = math.inf, 0.0, None
    for chunk in np.array_split(rows, math.ceil(len(rows) / 512)):
        frames = transforms(model, chunk)
        hand = tips(frames)
        dist = min(dist, cross_arm_distances(frames, hand).min())
        joined = hand if previous is None else np.concatenate((previous, hand))
        hand_speed = max(
            hand_speed,
            np.linalg.norm(np.diff(joined, axis=0), axis=2).max(initial=0) * HZ,
        )
        previous = hand[-1:]
    return dict(
        elbow=peaks[0],
        velocity=peaks[1],
        acceleration=peaks[2],
        jerk=peaks[3],
        tip=hand_speed,
        min_cross_arm_m=dist,
        limits_pass=bool(
            np.all(peaks <= np.array([speed, 0.05, ACC, JERK]) + 1e-5)
            and hand_speed <= TIP + 1e-6
        ),
    )


def packet(model, template, rows, ends):
    action = dict(
        kind=template["preparation_profile"],
        model_id=model.id,
        request_id=template["request_id"],
        carry_policy=template["carry_policy"],
        default_pose_policy=template["default_pose_policy"],
        pose_scene_override_policy=template["pose_scene_override_policy"],
        operator_direct=True,
        preparation_binding=template["preparation_binding"],
    )
    request = json.dumps(
        dict(start=template["start"], action=action), separators=(",", ":")
    )
    links = []
    for q in rows[np.rint(np.linspace(0, len(rows) - 1, 33)).astype(int)]:
        f = model.transforms(q)
        h = model.tips(q)
        links.append(
            [f[n][:3, 3].tolist() for n in LINKS[:8]]
            + [h[0].tolist()]
            + [f[n][:3, 3].tolist() for n in LINKS[8:]]
            + [h[1].tolist()]
        )
    preview = dict(
        template["preparation_preview"], duration=ends[-1], stages=ends, links=links
    )
    plan = dict(
        template, path=rows.tolist(), duration=ends[-1], preparation_preview=preview
    )
    plan["digest"] = wire.digest(request, template["collision_profile"], plan)
    preview["digest"] = plan["digest"]
    return dict(request=request, plan=plan)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--profile",
        type=Path,
        default=ROOT / "tests/Axol.Motion.Tests/sdk-0237-motion-profile.json",
    )
    parser.add_argument(
        "--modes",
        nargs="+",
        choices=["quintic", "ruckig", "toppra", "toppra-smooth", "toppra-smooth-tuned"],
        default=["quintic", "ruckig", "toppra", "toppra-smooth", "toppra-smooth-tuned"],
    )
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    data = json.loads(Path(__file__).with_name("fixture.json").read_text())
    template = data["template"]
    profile = json.loads(args.profile.read_text(encoding="utf-8-sig"))
    frozen = json.loads(
        json.loads(
            (ROOT / "tests/Axol.Motion.Tests/sdk-0237-motion-profile.json").read_text()
        )["definition"]
    )
    current = json.loads(profile["definition"])
    for key in set(frozen) | set(current):
        if key not in {"sdk_version", "training"} and frozen.get(key) != current.get(
            key
        ):
            raise ValueError("Calibration changed: " + key)
    assert (
        hashlib.sha256(profile["definition"].encode()).hexdigest()
        == profile["profile_id"]
    )
    template["collision_profile"] = profile["profile_id"]
    urdf = out / "model.urdf"
    urdf.write_bytes(json.loads(profile["definition"])["urdf"].encode())
    model = Model(urdf)
    assert (
        model.id == template["model_id"]
        and profile["profile_id"] == template["collision_profile"]
    )
    direct = np.array([template["start"], template["target"]])
    results = []
    for route, points in [
        ("direct", direct),
        ("archived", np.array(data["archived_points"])),
    ]:
        for speed in (0.015, 0.020):
            for mode in args.modes:
                times = []
                for repeat in range(3):
                    begin = perf_counter()
                    rows, ends = schedule(model, points, speed, mode)
                    times.append(perf_counter() - begin)
                    fingerprint = hashlib.sha256(rows.tobytes()).hexdigest()
                    if repeat == 0:
                        first = fingerprint
                    assert fingerprint == first
                r = dict(
                    route=route,
                    speed=speed,
                    mode=mode,
                    seconds=ends[-1],
                    holds=len(ends) - 1,
                    samples=len(rows),
                    plan_p50=np.median(times),
                    plan_p95=np.percentile(times, 95),
                    **score(model, rows, ends, speed),
                )
                if r["limits_pass"] and ends[-1] + 0.2 * r["holds"] <= 600:
                    payload = packet(model, template, rows, ends)
                    begin = perf_counter()
                    wire.accept_plan(
                        model,
                        None,
                        json.loads(payload["request"]),
                        payload["request"],
                        template["collision_profile"],
                        payload["plan"],
                        {"default_contact_threshold": 6.0},
                    )
                    r["workstation_adapter_s"] = perf_counter() - begin
                    name = f"{route}-{speed:.3f}-{mode}.json.gz"
                    (out / name).write_bytes(
                        gzip.compress(
                            json.dumps(
                                payload, separators=(",", ":"), allow_nan=False
                            ).encode(),
                            1,
                        )
                    )
                    r["packet"] = name
                results.append(r)
                print(json.dumps(r), flush=True)
                (out / "results.json").write_text(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
