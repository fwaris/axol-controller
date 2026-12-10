"""Run independent local policy and planning replays concurrently. No robot access."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import time

from compare import CAPTURES, sha


def run(args, mode, dest):
    dest.mkdir()
    bench = Path(__file__).resolve().parents[1] / "Axol.Preflight.Replay/bin"
    replay = bench / "Release/net11.0/Axol.Preflight.Replay.exe"
    dll = (bench / "gpu-wide-build/release/axol_camera.dll" if mode == "cuda-wide"
           else replay.with_name("axol_camera.dll"))
    env = os.environ.copy()
    env["PATH"] = str(Path(env["CUDA_PATH"]) / "bin/x64") + os.pathsep + env["PATH"]
    env.update(AXOL_REPLAY_TRIALS="2", AXOL_REPLAY_NATIVE_LIBRARY=str(dll))
    env.pop("AXOL_REPLAY_SPECULATIVE", None)
    if mode == "cuda-wide":
        env["AXOL_REPLAY_SPECULATIVE"] = "1"
    policy_bin = args.binaries / "policy.exe"
    replay_bin = args.binaries / "blaze_replay.exe"
    cmd = [replay_bin, "--backend", "blaze-opt", "--policy-bin", policy_bin,
           args.model, args.graph, dest / "policy", "timing"]
    times = []
    planners = []
    previous = 0
    with (dest / "policy.log").open("w") as log, (dest / "planning.jsonl").open("w") as plans:
        with subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT) as policy:
            planner = None
            raw = dest / "policy/requests.jsonl"
            while True:
                lines = raw.read_bytes().splitlines(keepends=True) if raw.exists() else []
                complete = [line for line in lines if line.endswith(b"\n")]
                now = time.time()
                for line in complete[previous:]:
                    row = json.loads(line)
                    times.append((now - row["seconds"], now, row))
                previous = len(complete)
                if planner and planner.poll() is not None:
                    if planner.returncode:
                        raise RuntimeError(f"planner exited {planner.returncode}")
                    planners[-1][1] = now
                    planner = None
                if policy.poll() is not None and (previous == 33 or policy.returncode):
                    break
                if policy.poll() is not None:
                    raise RuntimeError("policy exited with an incomplete request log")
                if mode != "policy-only" and previous >= 8 and not planner:
                    planner = subprocess.Popen([replay, *[args.captures / c for c in CAPTURES]],
                                               env=env, stdout=plans)
                    planners.append([now, None])
                time.sleep(0.025)
            if planner:
                if planner.wait():
                    raise RuntimeError("planner failed")
                planners[-1][1] = time.time()
            if policy.returncode:
                raise RuntimeError(f"policy failed; see {log.name}")
    measured = []
    with (dest / "requests.jsonl").open("w") as out:
        for start, end, row in times:
            actions = row.pop("actions")
            row["actions_sha256"] = hashlib.sha256(json.dumps(actions).encode()).hexdigest()
            row["planner_process_overlap_s"] = sum(max(0, min(end,b)-max(start,a)) for a,b in planners)
            row["observed_completion_unix_s"] = end
            if row["phase"] == "measured":
                measured.append(row)
            print(json.dumps(row), file=out)
    latencies = sorted(r["seconds"] for r in measured)
    assert len(latencies) == 16
    summary = dict(mode=mode, requests=len(measured), policy_p50_s=statistics.median(latencies),
                   policy_p95_s=latencies[math.ceil(.95*len(latencies))-1],
                   policy_seconds=sum(latencies), overlap_seconds=sum(r["planner_process_overlap_s"] for r in measured),
                   planner_process_intervals=planners, policy_sha256=sha(policy_bin), planner_sha256=sha(dll))
    (dest / "metrics.json").write_text(json.dumps(summary, indent=2))
    print(mode, summary["policy_p95_s"], flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    for key in ("captures", "model", "graph", "binaries", "out"):
        p.add_argument("--"+key, required=True, type=Path)
    p.add_argument("--rounds", type=int, default=1)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    modes = ["policy-only", "cpu", "cuda-wide"]
    for round_index in range(args.rounds):
        for mode in modes[round_index%3:] + modes[:round_index%3]:
            run(args, mode, args.out / f"r{round_index+1}-{mode}")
