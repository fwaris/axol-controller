"""Round the archived route's internal corners, then recheck the complete 120 Hz trajectory."""

import gzip
import json
import math
from pathlib import Path
import sys
from time import perf_counter

import numpy as np
from scipy.interpolate import BPoly
from scipy.ndimage import uniform_filter1d
import toppra as ta
from compare import HZ, JERK, ACC, TIP, Model, all_tips, score, packet, wire


def curve(points):
    # Remove only collinear, forward interior samples from this clear-scene archive.
    knots = []
    for q in np.asarray(points):
        while len(knots) > 1:
            u, v = knots[-1] - knots[-2], q - knots[-1]
            if np.dot(u, v) < (1 - 1e-12) * np.linalg.norm(u) * np.linalg.norm(v):
                break
            knots.pop()
        knots.append(q)
    controls = []
    lengths = [0.0]
    last = knots[0]

    def add(a, b, c, span):
        controls.append([a, b, c])
        lengths.append(lengths[-1] + span)

    for a, b, c in zip(knots, knots[1:], knots[2:]):
        left, right = np.linalg.norm(b - a), np.linalg.norm(c - b)
        r = 0.2 * min(left, right)
        entry, exit = b - r * (b - a) / left, b + r * (c - b) / right
        add(last, (last + entry) / 2, entry, np.linalg.norm(entry - last))
        add(entry, b, exit, 2 * r)
        last = exit
    add(last, (last + knots[-1]) / 2, knots[-1], np.linalg.norm(knots[-1] - last))
    return BPoly(np.swapaxes(controls, 0, 1), lengths), lengths[-1]


def retime(model, path, low, high, speed):
    s = np.linspace(low, high, 1025)
    joints = path(s)
    hands = all_tips(model, joints)
    hand_arc = np.vstack(
        (np.zeros(2), np.cumsum(np.linalg.norm(np.diff(hands, axis=0), axis=2), axis=0))
    )
    aug = ta.SplineInterpolator(s, np.column_stack((joints, hand_arc)))
    vel = np.array([speed if i in (3, 10) else 0.05 for i in range(14)] + [TIP, TIP])
    vel *= 0.9995  # Leave 0.05% for spline discretization and check the actual FK samples below.
    accel = np.array([ACC] * 14 + [1e3, 1e3])
    alg = ta.algorithm.TOPPRA(
        [
            ta.constraint.JointVelocityConstraint(vel),
            ta.constraint.JointAccelerationConstraint(accel),
        ],
        aug,
        gridpoints=s,
        solver_wrapper="seidel",
        parametrizer="ParametrizeConstAccel",
    )
    traj = alg.compute_trajectory(0.0, 0.0)
    if traj is None:
        raise ValueError("Blended route infeasible")
    t = np.linspace(0, traj.duration, math.ceil(traj.duration * HZ) + 1)
    rows = traj(t)[:, :14]
    half = math.ceil(ACC / JERK * HZ)
    rows = uniform_filter1d(
        np.pad(rows, ((half + 1, half + 1), (0, 0)), mode="edge"), 2 * half + 1, axis=0
    )
    rows[0], rows[-1] = joints[0], joints[-1]
    if len(rows) - 1 > 150 * HZ:
        mid = (low + high) / 2
        return retime(model, path, low, mid, speed) + retime(
            model, path, mid, high, speed
        )
    return [rows]


def main(directory, profile):
    data = json.loads(Path(__file__).with_name("fixture.json").read_text())
    template = data["template"]
    template["collision_profile"] = json.loads(profile.read_text())["profile_id"]
    model = Model(directory / "model.urdf")
    result = []
    for speed in (0.015, 0.020):
        times = []
        for run in range(3):
            start = perf_counter()
            path, length = curve(data["archived_points"])
            parts = retime(model, path, 0, length, speed)
            rows = np.concatenate([parts[0]] + [p[1:] for p in parts[1:]])
            times.append(perf_counter() - start)
            if run == 0:
                reference = rows.copy()
            else:
                assert np.array_equal(reference, rows)
        ends = (np.cumsum([len(p) - 1 for p in parts]) / HZ).tolist()
        row = dict(
            route="archived",
            mode="blend-toppra",
            speed=speed,
            seconds=ends[-1],
            holds=len(ends) - 1,
            plan_p50=np.median(times),
            plan_p95=np.percentile(times, 95),
            **score(model, rows, ends, speed),
        )
        if row["limits_pass"]:
            payload = packet(model, template, rows, ends)
            wire.accept_plan(
                model,
                None,
                json.loads(payload["request"]),
                payload["request"],
                template["collision_profile"],
                payload["plan"],
                {"default_contact_threshold": 6.0},
            )
            name = f"blended-{speed:.3f}.json.gz"
            (directory / name).write_bytes(
                gzip.compress(json.dumps(payload, separators=(",", ":")).encode(), 1)
            )
            row["packet"] = name
        result.append(row)
        print(row, flush=True)
    (directory / "blends.json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
