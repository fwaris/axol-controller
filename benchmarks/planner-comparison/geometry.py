"""Replay the measured start and accepted prefixes through the tip-slope samplers."""
import argparse
import json
import os
import statistics
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from report import read_rows, write_table


def main():
    p=argparse.ArgumentParser()
    for name in ("trials","captures","binary","out"):
        p.add_argument("--"+name, type=Path, required=True)
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    cases=[]
    for row in read_rows(args.trials):
        if row["implementation"]!="cpu" or not row["accepted_rows"] or any(c["capture"]==row["capture"] for c in cases):
            continue
        folder=args.captures / row["capture"]
        profile=json.loads((folder/"planning-profile.json").read_text())
        urdf=json.loads(profile["definition"])["urdf"]
        joints=ET.fromstring(urdf).findall("joint")
        roots={j.find("parent").get("link") for j in joints}-{j.find("child").get("link") for j in joints}
        if len(roots)!=1:
            raise ValueError("ambiguous URDF root")
        start=json.loads((folder/"planning-request.json").read_text())["action"]["state"]
        cases.append(dict(capture=row["capture"],urdf=urdf,root=roots.pop(),rows=[start,*row["accepted_rows"]]))
    if not cases:
        raise ValueError("no accepted paths")
    env=os.environ.copy()
    env["PATH"]=str(Path(env["CUDA_PATH"])/"bin/x64")+os.pathsep+env["PATH"]
    with tempfile.TemporaryDirectory() as temp:
        fixture=Path(temp)/"cases.json"
        fixture.write_text(json.dumps(cases))
        with (args.out/"trials.jsonl").open("w") as out:
            subprocess.run([args.binary,fixture],env=env,stdout=out,check=True)
    records=read_rows(args.out/"trials.jsonl")
    groups=[]
    for case in cases:
        for mode in ("cpu","parallel_cpu","cuda"):
            trials=[r for r in records if r["capture"]==case["capture"] and r["implementation"]==mode]
            assert len(trials)==150
            times=sorted(r["ms"] for r in trials)
            groups.append(dict(capture=case["capture"],implementation=mode,n=len(times),
                fk_samples=2*trials[0]["edges_per_arm"]*65, median_ms=statistics.median(times),
                p95_ms=times[142], max_abs_error=max(r["max_abs_error"] for r in trials)))
    write_table(args.out/"summary.csv",groups)


if __name__=="__main__":
    main()
