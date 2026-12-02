"""Summarize trajectory times, seeded search, and the actual robot-side validation receipts."""

import argparse
import json
from pathlib import Path
import numpy as np


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def lines(path):
    return [
        json.loads(line)
        for line in path.read_text(encoding="utf-8-sig").splitlines()
        if line.startswith("{")
    ]


def percentile(values, p):
    return float(np.percentile(values, p))


def main(root, output):
    cpu = read(root / "table-comparison-live/results.json") + read(
        root / "table-tuned/results.json"
    )
    blends = read(root / "table-blends/blends.json")
    audits = read(root / "table-search-audit/search-audit.json")
    rrt = [read(p) for p in sorted((root / "table-comparison").glob("seed-*.json"))]
    gpu = lines(root / "table-gpu-final/gpu.jsonl")
    receipts = {}
    for receipt in lines(root / "table-serial-sdk" / "jetson.jsonl"):
        if "packet" in receipt:
            receipts[receipt["packet"]] = receipt
    records = []
    for r in cpu + blends:
        records.append(
            dict(
                r,
                label=r["route"] + " / " + r["mode"],
                p50=r["plan_p50"],
                p95=r["plan_p95"],
            )
        )
    for r in audits:
        if r["name"].startswith("gpu-native") or r["name"].startswith("gpu-polyline"):
            attempts = [
                x["search_s"]
                for x in gpu
                if x["speed"] == r["speed"] and x["seed"] != 1
            ]
            retime = r.get("retime_s", 0)
            records.append(
                dict(
                    r,
                    label=r["name"].rsplit("-", 1)[0],
                    p50=percentile(attempts, 50) + retime,
                    p95=percentile(attempts, 95) + retime,
                )
            )
        if r["name"].startswith("rrt-raw-best"):
            seed = int(r["name"].split("-")[-1])
            sample = next(x for x in rrt if x["seed"] == seed)
            times = next(
                x["seeds"]
                for x in audits
                if x["name"] == "rrt-raw-times" and x["speed"] == r["speed"]
            )
            elapsed = sample["search_s"] + next(
                x["retime_s"] for x in times if x["seed"] == seed
            )
            records.append(dict(r, label=r["name"], p50=elapsed, p95=None))
    for speed in (0.015, 0.020):
        assert len(rrt) == 30 and all(s["exact"] and s["shortcut_direct"] for s in rrt)
        direct = next(
            x
            for x in cpu
            if x["speed"] == speed and x["route"] == "direct" and x["mode"] == "ruckig"
        )
        latency = [s["search_s"] + s["shortcut_s"] for s in rrt]
        records.append(
            dict(
                direct,
                label="RRT + direct shortcut / ruckig",
                p50=percentile(latency, 50) + direct["plan_p50"],
                p95=percentile(latency, 95) + direct["plan_p95"],
            )
        )
    for r in records:
        if "packet" in r:
            v = receipts[r["packet"]]
            r["sdk"] = v
            if v["accepted"]:
                r["total"] = r["seconds"] + 0.2 * r["holds"] + v["seconds"] + r["p50"]
    gpu = [dict(x) for x in gpu]
    production = read(root / "table-comparison/production.json")
    measurements = dict(
        production_baseline=production,
        records=records,
        rrt_search=[{k: v for k, v in s.items() if k != "points"} for s in rrt],
        gpu_search=gpu,
        raw_search_audit=audits,
        profile=json.loads((root / "table-comparison/live-profile.json").read_text())[
            "profile_id"
        ],
    )
    output.mkdir(exist_ok=True, parents=True)
    (output / "measurements.json").write_text(
        json.dumps(measurements, indent=2, allow_nan=False) + "\n"
    )
    text = [
        "# VR Ready to splayed Table Ready benchmark",
        "",
        "The recorded move used the clear-scene override and no tabletop. The Jetson ran its installed SDK 0.2.48 numerical validator. The benchmark sent no motion commands.",
        "",
        "A projected total adds workstation search and retiming, median warm Jetson acceptance, scheduled motion, and the mandatory 0.2 s per intermediate hold. It excludes network and UI latency, workstation production packaging, cold initialization, and extra time for physical settling. All times below are seconds.",
        "",
    ]
    text.extend(
        [
            "## Decision",
            "",
            "Advance the direct scalar Ruckig trajectory to a supervised tracking trial. Compare against tuned direct TOPP-RA under the prespecified one-second tie rule. Route search adds little on this unobstructed transition. The current controller still uses its existing quintic clock.",
            "",
        ]
    )
    for speed in (0.015, 0.020):
        direct = {
            r["label"]: r for r in records if r["speed"] == speed and "total" in r
        }
        base = direct["direct / quintic"]
        scurve = direct["direct / ruckig"]
        tuned = direct["direct / toppra-smooth-tuned"]
        text.append(
            f"- At {speed:.3f} rad/s, projected totals are {scurve['total']:.2f} s for Ruckig, {tuned['total']:.2f} s for tuned TOPP-RA, and {base['total']:.2f} s for quintic. Ruckig reduces scheduled motion by {100 * (1 - scurve['seconds'] / base['seconds']):.1f}%."
        )
    text.append("")
    for speed in (0.015, 0.020):
        text.extend(
            [
                f"## Elbow limit {speed:.3f} rad/s",
                "",
                "| Candidate | Plan p50 / p95 | Jetson | Motion | Holds | Total | SDK margin mm | Peak acceleration | Peak jerk |",
                "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
            ]
        )
        subset = sorted(
            (r for r in records if r["speed"] == speed),
            key=lambda x: x.get("total", float("inf")),
        )
        for r in subset:
            v = r.get("sdk", {})
            fmt = lambda x, d: "—" if x is None else f"{x:.{d}f}"
            margin = v.get("min_sdk_margin_m")
            text.append(
                f"| {r['label']} | {fmt(r['p50'], 3)} / {fmt(r['p95'], 3)} | {fmt(v.get('seconds'), 2)} | "
                f"{r['seconds']:.2f} | {r['holds']} | {fmt(r.get('total'), 2)} | {fmt(None if margin is None else 1000 * margin, 2)} | "
                f"{r['acceleration']:.5f} | {r['jerk']:.5f} |"
            )
        text.append("")
    text.extend(["## Search and timing details", ""])
    for speed in (0.015, 0.020):
        runs = [r for r in gpu if r["speed"] == speed]
        assert len(runs) == 30 and len({r["seed"] for r in runs}) == 30
        warm = [r["search_s"] for r in runs[1:]]
        text.append(
            f"- cuRobo at {speed:.3f} rad/s returned {sum(r['solution'] for r in runs)}/30 native solutions. Its first solver construction plus search took {runs[0]['setup_s'] + runs[0]['search_s']:.2f} s. Subsequent synchronized search p50/p95 was {percentile(warm, 50):.3f}/{percentile(warm, 95):.3f} s. Previously compiled kernels were available. Native samples exceeded the experimental jerk ceiling. At 0.015 rad/s they also required a stage boundary. The converted GPU polyline was independently retimed and validated."
        )
    raw = [r["search_s"] for r in rrt]
    text.append(
        f"- RRT-Connect found {sum(r['exact'] for r in rrt)}/30 exact routes. All 30 admitted the same direct shortcut. Raw search p50/p95 was {percentile(raw, 50):.3f}/{percentile(raw, 95):.3f} s. Combined route-search and retimer percentiles are additive estimates from separate timings."
    )
    text.extend(
        [
            "",
            "Three production F# runs on the live profile reproduced 34,645 and 25,985 samples. Median full planner times at 0.015 and 0.020 rad/s were "
            + " and ".join(
                f"{percentile([x['planning_s'] for x in production if x['speed'] == speed], 50):.3f} s"
                for speed in (0.015, 0.020)
            )
            + ". The three deterministic retimer trials give a descriptive p95.",
            "",
        ]
    )
    text.extend(
        [
            "The SDK margin is the smallest clearance above the specific pair’s rejection threshold across all samples. Acceleration is in rad/s² and jerk is in rad/s³. A missing total means the candidate failed a benchmark requirement or the SDK check. All per-run values and statuses are in measurements.json.",
            "",
            "The direct shortcut and the direct Ruckig run produce the same trajectory and share its SDK receipt. Raw RRT rows show the quickest schedule out of 30 seeds and the planning time for that individual seed. Only the shortest raw schedule at each speed was submitted to the SDK.",
        ]
    )
    (output / "results.md").write_text("\n".join(text) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    main(args.root, args.output)
