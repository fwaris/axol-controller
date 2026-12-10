"""Join field traces on identity and replay refill policies with identical service times."""
import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"robot"))
from task_executor import handoff_delay, refill_estimate


def read_file(path):
    return json.loads(path.read_text(encoding="utf-8-sig")) if path.exists() else {}


def percentile(values,fraction):
    return sorted(values)[math.ceil(fraction*len(values))-1] if values else None


def save(path,rows):
    if rows:
        with path.open("w", newline="") as out:
            w=csv.DictWriter(out,fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def desktop_events(folder):
    entries=[]
    for path in folder.glob("desktop.jsonl*"):
        with path.open(encoding="utf-8-sig") as f:
            for line in f:
                v=json.loads(line)
                e=v.get("entry") or {}
                if e.get("category")=="robot.trace":
                    fields=e.get("fields") or {}
                    entries.append((e["at"],v.get("session"),fields.get("generation"),e["event"],fields.get("details") or {}))
    return sorted(entries,key=lambda x:x[0])


def compare(trace,cycles,out):
    accepted={}
    legacy={}
    progress={}
    capture={}
    handoffs={}
    for _,session,generation,event,d in trace:
        key=(session,generation,d.get("plan_id"))
        if event=="validated" and d.get("observation_to_accept_s") is not None:
            legacy[key]=(d["observation_to_accept_s"],d["seconds"])
        if event=="successor_accept" and d.get("parent_plan_id"):
            accepted[key]=d
        if event=="source_progress":
            progress[key]=d
        if event=="handoff":
            handoffs[key]=d
        if event=="successor_capture":
            capture[(session,generation,d.get("run_id"),d.get("observation_id"),d.get("parent_plan_id"))]=d
    joined=[]
    closes=[]
    for key,a in accepted.items():
        oid=a["observation_id"]
        # Log identifiers are UUIDs. Never use arbitrary trace strings as a filesystem path.
        from uuid import UUID
        folder=cycles/str(UUID(oid))
        ws=read_file(folder/"solved-ik.json")
        upload=read_file(folder/"upload.json")
        if (ws.get("observation_id"),ws.get("run_id"),ws.get("parent_plan_id"))!=(oid,a["run_id"],a["parent_plan_id"]): ws={}
        if (upload.get("observation_id"),upload.get("run_id"))!=(oid,a["run_id"]):upload={}
        c=capture.get((*key[:2],a["run_id"],oid,a["parent_plan_id"]),{})
        h=handoffs.get(key,{})
        p=progress.get(key,{})
        joined.append(dict(run=a["run_id"],observation=oid,parent=a["parent_plan_id"],plan=key[-1],
            exposure_to_accept_s=a["exposure_to_accept_s"],handoff_margin_s=a["handoff_margin_s"],
            transport=upload.get("transport"),exposure_to_handoff_s=h.get("exposure_to_handoff_s"),inference_s=a.get("inference_s"),
            ik_retarget_s=ws.get("ik_and_retarget_seconds"),upload_receipt_rtt_s=upload.get("submission_roundtrip_seconds"),
            validation_s=a.get("validation_s"),baseline_lead_s=c.get("baseline_lead_s"),
            predicted=a.get("predicted_rows"),solved=a.get("solved_rows"),accepted=a.get("accepted_rows"),executed=p.get("executed_rows")))
        for row in ws.get("closing_rows",[]):
            i=row["source_index"]
            crossed=None if not p else p["first_source_index"]<=i<p["first_source_index"]+p["executed_rows"]
            closes.append(dict(observation=oid,plan=key[-1],source_index=i,executed_source_index=i if crossed else None,arm=row["arm"],crossed_in_available_feedback=crossed,
                vertical_correction_mm=row["vertical_correction_mm"],requested_pose=json.dumps(row["requested_pose"]),accepted_pose=json.dumps(row["accepted_pose"])))
    save(out/"joined.csv",joined)
    save(out/"grasp-events.csv",closes)
    return list(legacy.values()),joined


def simulate(cycles,out):
    # Compare the adapter's splice and admission rules on a virtual robot clock.
    # Archived durations include real capture/transport/validation latency.
    # Inference lead and parent horizon are scenario inputs because old traces
    # do not bind them to individual successors.
    trials=[]
    for window in (3.,6.,12.):
        for policy in ("existing","matched_p95"):
            history=[]
            previous_planning=1.
            for i,(latency,planning) in enumerate(cycles):
                baseline=handoff_delay(previous_planning)+1.
                lead,method=refill_estimate(history,previous_planning,1.)
                if policy=="existing" or method=="baseline":
                    start=0.
                    splice=baseline
                else:
                    # Last instant before the validated stop reserve begins.
                    latest=math.nextafter(window,0.)
                    start=max(0.,latest-lead)
                    splice=start+lead
                admissible=splice<window
                handed_off=admissible and start+latency<splice
                if handed_off:history=(history+[latency])[-64:]
                # A missed successor follows the validated stop. A new stationary
                # observation is required. Replay the next measured service time
                # as that fresh retry, with no controller/UI delay.
                retry_latency=cycles[(i+1)%len(cycles)][0]
                hold=0. if handed_off else retry_latency
                trials.append(dict(window_s=window,policy=policy,case=i,lead_s=splice-start,
                    request_s=start,latency_s=latency,missed=int(not handed_off),
                    age_at_handoff_s=splice-start if handed_off else None,
                    simulated_hold_s=hold,progress_via_handoff=int(handed_off)))
                if admissible:previous_planning=planning
    save(out/"schedule-trials.csv",trials)
    summary=[]
    for window,policy in sorted({(r["window_s"],r["policy"]) for r in trials}):
        rows=[r for r in trials if (r["window_s"],r["policy"])==(window,policy)]
        ages=[r["age_at_handoff_s"] for r in rows if not r["missed"]]
        summary.append(dict(window_s=window,policy=policy,requests=len(rows),missed=sum(r["missed"] for r in rows),
            successor_handoffs=len(ages),median_observation_age_at_handoff_s=statistics.median(ages) if ages else None,
            simulated_stationary_hold_s=sum(r["simulated_hold_s"] for r in rows)))
    save(out/"schedule-summary.csv",summary)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for name in ("logs","cycles","out"):p.add_argument("--"+name,required=True,type=Path)
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    latencies,joined=compare(desktop_events(args.logs),args.cycles,args.out)
    if not latencies and not joined:raise ValueError("No measured robot-clock exposure-to-acceptance samples")
    if latencies:simulate(latencies,args.out)
    latencies=[v[0] for v in latencies] or [r["exposure_to_accept_s"] for r in joined]
    print(json.dumps(dict(measured_plan_latencies=len(latencies),fully_keyed_successors=len(joined),median_s=statistics.median(latencies),p95_s=percentile(latencies,.95))))
