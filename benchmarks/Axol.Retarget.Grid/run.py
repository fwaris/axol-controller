"""Alternate CPU and GPU replays. Only local frozen observations are opened."""
import csv, hashlib, json, os, statistics, subprocess, sys
from pathlib import Path
root=Path(__file__).resolve().parent
repo=root.parents[1]
cases=list(json.loads((repo/'temp/benchmarks/planner-comparison/results/wide-01/manifest.json').read_text())['captures'])
out=root/sys.argv[1]
out.mkdir(exist_ok=False)
exe=root/'bin/Release/net11.0/Axol.Preflight.Replay.exe'
capture=Path('D:/s/diagnostics/axol-cycles')
env=os.environ.copy()
env['PATH']=str(root)+os.pathsep+str(Path(env['CUDA_PATH'])/'bin/x64')+os.pathsep+env['PATH']
env['AXOL_REPLAY_TRIALS']='2'
for key in ['AXOL_REPLAY_NATIVE_LIBRARY','AXOL_REPLAY_SPECULATIVE']:
    env.pop(key,None)
manifest=json.loads((repo/'temp/benchmarks/planner-comparison/results/wide-01/manifest.json').read_text())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
for c,files in manifest['captures'].items():
    for f,digest in files.items():
        assert sha(capture/c/f)==digest
candidate=sys.argv[2] if len(sys.argv)>2 else 'gpu'
assert candidate in ('gpu','fallback')
binaries=[exe,exe.with_suffix('.dll'),exe.with_name('axol_camera.dll'),root/'grid.dll']
if candidate=="fallback":binaries.append(exe.with_name("axol_replay_primary.dll"))
(out/'manifest.json').write_text(json.dumps(dict(captures=manifest['captures'],gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version','--format=csv,noheader'],text=True).strip(),binaries={p.name:sha(p) for p in binaries},rounds=3, trials=2),indent=2))
records=[]
with (out/'trials.jsonl').open('w') as log:
    for rnd in range(3):
        for mode in (['cpu',candidate] if rnd%2==0 else [candidate,'cpu']):
            env['REPLAY_GRID']={'gpu':'1','cpu':'0','fallback':'fallback'}[mode]
            with subprocess.Popen([exe,*[capture/c for c in cases]],env=env,stdout=subprocess.PIPE,text=True) as proc:
                for line in proc.stdout:
                    r=json.loads(line)
                    r.update(mode=mode,round=rnd+1)
                    records.append(r)
                    print(json.dumps(r),file=log,flush=True)
                    print(mode,rnd+1,r['capture'][:8],r['detail'],round(r['planning_ms']),flush=True)
            if proc.returncode: raise RuntimeError(proc.returncode)
with (out/'summary.csv').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow(['capture','mode','accepted_trials','total_trials','warm_stage_median_ms','warm_plan_median_ms','outcomes','max_accepted_joint_delta_vs_cpu_rad','max_accepted_jaw_delta_vs_cpu'])
    for c in cases:
        ref=next(r['accepted_rows'] for r in records if r['mode']=='cpu' and r['capture']==c)
        for mode in ['cpu',candidate]:
            rows=[r for r in records if r['mode']==mode and r['capture']==c]
            warm=[r for r in rows if r['trial']==2]
            assert len(rows)==6
            pairs=[(p,q) for r in rows if len(r['accepted_rows'])==len(ref) for p,q in zip(ref,r['accepted_rows'])]
            delta=lambda cols: max((abs(p[j]-q[j]) for p,q in pairs for j in cols),default=None)
            w.writerow([c,mode,sum(r['status']=='accepted' for r in rows),6,statistics.median(r['ik_and_retarget_ms'] for r in warm),statistics.median(r['planning_ms'] for r in warm),' | '.join(sorted({r['detail'] for r in rows})),delta([*range(7),*range(8,15)]),delta([7,15])])
