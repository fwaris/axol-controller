"""Generate comparable tables from completed replays without rerunning the robot stack."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path


def read_rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def write_table(path, rows):
    if rows:
        with path.open("w", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def planners(root):
    groups = []
    for source in sorted(root.glob("*/manifest.json")):
        directory = source.parent
        rows = read_rows(directory / "trials.jsonl")
        for capture in sorted({r["capture"] for r in rows}):
            selected = [r for r in rows if r["capture"] == capture]
            baseline = next(r for r in selected if r["implementation"] == "cpu")
            for impl in sorted({r["implementation"] for r in selected}):
                trials = [r for r in selected if r["implementation"] == impl]
                warm = [r for r in trials if r["trial"] == 2]
                durations = [r["planning_ms"] for r in warm]
                matches = sum(r["detail"] == baseline["detail"] and
                              r["accepted_rows"] == baseline["accepted_rows"] and
                              r["attempted_rows"] == baseline["attempted_rows"] for r in trials)
                groups.append(dict(dataset=directory.name, capture=capture, implementation=impl,
                    trials=len(trials), accepted=sum(r["status"]=="accepted" for r in trials),
                    exact_cpu_matches=matches, warm_trials=len(warm),
                    warm_median_ms=round(statistics.median(durations),3),
                    warm_min_ms=round(min(durations),3), warm_max_ms=round(max(durations),3),
                    warm_ik_retarget_median_ms=round(statistics.median(r["ik_and_retarget_ms"] for r in warm),3),
                    outcomes=" | ".join(sorted({r["detail"] for r in trials}))))
    return groups


def contention(root):
    groups=[]
    for path in sorted(root.glob("*/*/metrics.json")):
        s=json.loads(path.read_text())
        rows=read_rows(path.parent/"requests.jsonl")
        round_id = path.parent.name.split("-", 1)[0]
        baseline = read_rows(path.parent.parent / f"{round_id}-policy-only" / "requests.jsonl")
        reference = {r["case"]: r["actions_sha256"] for r in baseline if r["phase"] == "measured"}
        matches = sum(r["actions_sha256"] == reference[r["case"]] for r in rows if r["phase"] == "measured")
        groups.append(dict(dataset=path.parent.parent.name, condition=path.parent.name,
            matched_policy_action_chunks=matches,
            samples=s["requests"], policy_median_ms=1000*s["policy_p50_s"],
            policy_p95_ms=1000*s["policy_p95_s"],
            measured_process_overlap_pct=round(min(100,100*s["overlap_seconds"]/s["policy_seconds"]),4),
            model=rows[-1]["model"], contract_id=rows[-1]["contract_id"]))
    return groups


def readback(root):
    groups=[]
    for log in sorted(root.glob("*/server.log")):
        lines=[list(map(int,s.split()[1:])) for s in log.read_text().splitlines() if s.startswith("ACTION_READBACK ")]
        if not lines:
            continue
        requests=read_rows(log.parent/"requests.jsonl")
        if len(lines)!=len(requests):
            raise ValueError("Cannot associate action readbacks with requests")
        rows=[dict(phase=r["phase"],case=r["case"],bytes=n,queue_drain_ms=d/1e6,
                   ready_read_ms=t/1e6) for r,(n,d,t) in zip(requests,lines)]
        write_table(log.parent/"readback.csv",rows)
        measured=[r for r in rows if r["phase"]=="measured"]
        for field in ("ready_read_ms","queue_drain_ms"):
            values=sorted(r[field] for r in measured)
            groups.append(dict(dataset=log.parent.name,stage=field,observations=len(values),
                bytes=measured[0]["bytes"],median_ms=statistics.median(values),
                p95_ms=values[math.ceil(.95*len(values))-1],max_ms=max(values)))
    return groups


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("results",type=Path)
    root=parser.parse_args().results
    write_table(root/"planners.csv", planners(root))
    write_table(root/"contention.csv", contention(root))
    write_table(root/"readback.csv", readback(root))
