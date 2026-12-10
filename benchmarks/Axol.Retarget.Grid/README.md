# Offline GPU IK and table retargeting

This experiment replays three recorded bimanual Cosmos predictions from measured joint state. It compares the controller's parallel Rust CPU path with a different search implementation. The Windows CUDA kernel constructs every combination of 0–200 mm world-Z lift at 5 mm intervals and five elbow seed offsets per arm (205 candidates). A lane refines each candidate using the existing double-precision bounded IK solver. The next source row starts from the previously selected joints. Controller code verifies FK, table clearance, geometry and swept edges on CPU and runs timed-trajectory preflight on the resulting joint prefix. The CUDA experiment handles the recorded continuous trajectory requests only.

## Results

| Capture | CPU IK + retarget | GPU IK + retarget | CPU / GPU complete workstation time | Workstation decision |
|---|---:|---:|---:|---|
| 936da132 | 617 ms | 796 ms | 718 / 891 ms | Both accepted six rows |
| 999a4780 | 1,610 ms | 919 ms | 1,684 / 989 ms | Both accepted six rows |
| 9acdd3ff | 870 ms | 891 ms | 936 / 956 ms | Both rejected the gripper reversal |

Times are medians of the second trial in each of three rounds. Each round replayed the same three captures twice per implementation, with alternating CPU/GPU order across rounds. All 18 GPU decisions matched CPU and every accepted gripper command was identical. The largest joint difference on accepted rows was 9.65e-12 rad. The stage includes CPU selection and checks, synchronous transfers, per-arm device setup and all IK/retarget retries. The two methods use different candidate search strategies. These timings compare implementations and do not isolate a pure GPU hardware speedup.

Independent URDF forward kinematics confirms the right wrist was raised as much as 30.04 mm and 65.01 mm on the two positive captures. Across the accepted GPU commands, horizontal error relative to the original requested targets was at most 0.136 mm and orientation error at most 0.095 degrees. A corrected wrist target can differ appreciably from the original model prediction. Task completion, physical contact, Jetson acceptance and handoff deadlines were outside this offline experiment.

- [Full timing and acceptance table](../../temp/benchmarks/Axol.Retarget.Grid/results-01/summary.csv)
- [Per-trial timings, attempted prefix lengths and accepted joint rows](../../temp/benchmarks/Axol.Retarget.Grid/results-01/trials.jsonl)
- [Independent accepted wrist audit](../../temp/benchmarks/Axol.Retarget.Grid/results-01/wrist-audit.csv)
- [Fixture and binary hashes](../../temp/benchmarks/Axol.Retarget.Grid/results-01/manifest.json)
- [Held-out Cosmos serving under concurrent planning](../../temp/benchmarks/Axol.Retarget.Grid/load-01/summary.csv)

During the concurrent replay, policy p95 was 1.011 s alone, 1.012 s alongside CPU planning and 1.619 s alongside GPU retargeting. All 16 measured action chunks matched across conditions. Keep parallel Rust CPU as the default while the GPU serves Cosmos. A GPU fallback for hard rows after inference completes merits a separate scheduling test. Concurrent and standalone measurements cannot be added to estimate a live handoff deadline.

## Reproduce

From this directory in a Windows x64 Visual Studio developer shell with the CUDA toolkit and the archived captures available:

```powershell
python prepare.py
dotnet build Replay.fsproj -c Release
nvcc -O3 -arch=sm_120 -shared -I D:/s/repos/FsIK/rust/cuda grid.cu -o grid.dll
$results = "../../temp/benchmarks/Axol.Retarget.Grid"
python run.py "$results/new-results"
python audit.py "$results/new-results" D:/s/diagnostics/axol-cycles
python load_test.py --captures D:/s/diagnostics/axol-cycles --model D:/s/models/axol-cartesian-experiment --graph C:/s/repos/fsharness/temp/cosmos-policy-bakeoff/results/capture/blaze-policy-rust --binaries D:/s/repos/rust-cosmos/target/release --out "$results/new-load"
python summarize_load.py "$results/new-load"
```

The preparation script copies the action decoding, checkEdge implementation, freshness checks and replay entry from the local controller checkout into the experiment. It substitutes the candidate search for the experimental arm pipeline. The policy benchmark generates independent requests on loopback alongside continuous offline planning. It reports 16 warm measured requests per condition after startup and warmup. Its nearest-rank p95 is the slowest of those 16 requests. No hardware controller or transport is opened. The production solver and controller routing are unchanged.

