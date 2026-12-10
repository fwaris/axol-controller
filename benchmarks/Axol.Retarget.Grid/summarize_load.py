import csv,json,statistics,sys
from pathlib import Path
root=Path(sys.argv[1])
def rows(path):return [json.loads(s) for s in path.read_text().splitlines()]
reference={r["case"]:r["actions_sha256"] for r in rows(root/"r1-policy-only/requests.jsonl") if r["phase"]=="measured"}
with (root/"summary.csv").open("w",newline="") as out:
    w=csv.writer(out);w.writerow(["condition","n","matched_policy_outputs","policy_p50_ms","policy_p95_ms","planner_process_overlap_pct"])
    for prefix in ["policy-only","cpu","fallback" if (root/"r1-fallback").exists() else "cuda-grid"]:
        path=root/("r1-"+prefix)
        info=json.loads((path/"metrics.json").read_text())
        values=[r for r in rows(path/"requests.jsonl") if r["phase"]=="measured"]
        assert len(values)==len(reference)==16
        w.writerow([prefix,len(values),sum(reference[r['case']]==r['actions_sha256'] for r in values),1000*info['policy_p50_s'],1000*info['policy_p95_s'],min(100,100*info['overlap_seconds']/info['policy_seconds'])])
