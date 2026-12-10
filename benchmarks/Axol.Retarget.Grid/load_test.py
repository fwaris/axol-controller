"""Reuse the previous contention harness with the grid replay as the planner."""
import os,sys
from pathlib import Path
here=Path(__file__).resolve().parent
original=here.parents[1]/"benchmarks/planner-comparison"
sys.path.insert(0,str(original))
s=(original/"contention.py").read_text()
a=s.index('    bench = ')
b=s.index('    policy_bin =',a)
s=s[:a]+'''    bench = Path(__file__).resolve().parent / "bin/Release/net11.0"
    replay = bench / "Axol.Preflight.Replay.exe"
    dll = Path(__file__).resolve().parent / "grid.dll" if mode=="cuda-grid" else bench / "axol_camera.dll"
    env=os.environ.copy()
    env["PATH"]=str(Path(__file__).resolve().parent)+os.pathsep+str(Path(env["CUDA_PATH"])/"bin/x64")+os.pathsep+env["PATH"]
    env.pop("AXOL_REPLAY_NATIVE_LIBRARY", None)
    env.update(AXOL_REPLAY_TRIALS="2",REPLAY_GRID="1" if mode=="cuda-grid" else "0")
'''+s[b:]
s=s.replace('"cuda-wide"','"cuda-grid"')
if os.environ.get("AXOL_REPLAY_GPU_SLOT"):
    s=s.replace('"cuda-grid"','"fallback"').replace('REPLAY_GRID="1"','REPLAY_GRID="fallback"')
    s=s.replace('args.binaries / "policy.exe"', 'args.binaries / "examples/policy_priority.exe"')
exec(compile(s,str(original/"contention.py"),"exec"))
