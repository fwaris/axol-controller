"""Audit native GPU outputs and compare route-search paths with the scalar Ruckig retimer."""

import argparse
import gzip
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from compare import Model, packet, schedule, score, HZ, wire


def simplify(q, tolerance=0.0001):
    # Bound the maximum joint deviation from each retained chord.
    a, b = q[0], q[-1]
    d = b - a
    t = np.clip((q - a) @ d / max(d @ d, 1.0e-30), 0, 1)
    errors = abs(q - a - t[:, None] * d).max(axis=1)
    index = errors.argmax()
    if errors[index] <= tolerance:
        return [a, b]
    return simplify(q[: index + 1], tolerance)[:-1] + simplify(q[index:], tolerance)


def main(args):
    root = args.output
    root.mkdir(parents=True, exist_ok=True)
    t = json.loads(Path(__file__).with_name("fixture.json").read_text())["template"]
    t["collision_profile"] = json.loads(args.profile.read_text())["profile_id"]
    model = Model(args.gpu / "model.urdf")
    a, b = np.array(t["start"]), np.array(t["target"])
    assert model.id == t["model_id"]
    summary = []

    def inspect(name, speed, q, ends):
        result = dict(
            name=name,
            speed=speed,
            seconds=ends[-1],
            holds=len(ends) - 1,
            **score(model, q, ends, speed),
        )
        result["stages_pass"] = bool(
            max(np.diff([0] + ends)) <= 150 and ends[-1] + 0.2 * (len(ends) - 1) <= 600
        )
        if result["stages_pass"] and result["limits_pass"]:
            payload = packet(model, t, q, ends)
            wire.accept_plan(
                model,
                None,
                json.loads(payload["request"]),
                payload["request"],
                t["collision_profile"],
                payload["plan"],
                {"default_contact_threshold": 6.0},
            )
            filename = f"{name}-{speed:.3f}.json.gz"
            (root / filename).write_bytes(
                gzip.compress(json.dumps(payload, separators=(",", ":")).encode(), 1)
            )
            result["packet"] = filename
        summary.append(result)

    for speed in (0.015, 0.020):
        seen = {}
        for row in [
            json.loads(s) for s in (args.gpu / "gpu.jsonl").read_text().splitlines()
        ]:
            if row["speed"] != speed or not row["solution"]:
                continue
            p = np.load(args.gpu / f"gpu-{speed}-{row['seed']}.npy")
            key = hashlib.sha256(p.tobytes()).hexdigest()
            if key in seen:
                seen[key] += 1
                continue
            seen[key] = 1
            q = p.astype(float)
            assert np.max(abs(q[0] - a)) < 1e-6 and np.max(abs(q[-1] - b)) < 1e-6
            q[0], q[-1] = a, b
            inspect("gpu-native-" + key[:8], speed, q, [(len(q) - 1) / HZ])
            points = simplify(q)
            begin = perf_counter()
            rows, ends = schedule(model, points, speed, "ruckig")
            elapsed = perf_counter() - begin
            inspect("gpu-polyline-ruckig-" + key[:8], speed, rows, ends)
            summary[-1].update(retime_s=elapsed, waypoints=len(points))
        summary.append(dict(name="gpu-unique", speed=speed, frequencies=seen))
        records = []
        best = None
        for file in sorted(args.rrt.glob("seed-*.json")):
            seed = json.loads(file.read_text())
            if not seed["exact"]:
                records.append(dict(seed=seed["seed"], exact=False))
                continue
            pts = np.array(seed["points"])
            begin = perf_counter()
            rows, ends = schedule(model, pts, speed, "ruckig")
            elapsed = perf_counter() - begin
            records.append(
                dict(seed=seed["seed"], exact=True, seconds=ends[-1], retime_s=elapsed)
            )
            if best is None or ends[-1] < best[0]:
                best = ends[-1], rows, ends, seed["seed"]
        summary.append(dict(name="rrt-raw-times", speed=speed, seeds=records))
        if best is not None:
            inspect(f"rrt-raw-best-seed-{best[3]}", speed, best[1], best[2])
    (root / "search-audit.json").write_text(json.dumps(summary, indent=2))
    for row in summary:
        print({k: v for k, v in row.items() if k != "seeds"})


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    for name in ("output", "gpu", "rrt", "profile"):
        parser.add_argument("--" + name, type=Path, required=True)
    main(parser.parse_args())
