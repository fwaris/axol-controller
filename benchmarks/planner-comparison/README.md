# Workstation planner comparison

Three immutable Cosmos predictions are replayed with their original planning requests and robot profiles. The experiment runs offline and makes no robot connection. The controller selects the parallel Rust CPU solver in normal builds. Alternative DLLs are loaded only by the benchmark process.

## December 9 results and decision

Keep the parallel Rust CPU planner for single-robot Cosmos tasks and reserve the RTX for inference. Both candidate-refinement variants lost accepted motion on the two positive fixtures across all three rounds. That fails the admission criterion before an end-to-end speed claim could be made.

| Capture | CPU warm median, grouped / wide comparison | Grouped CUDA | Wide CUDA |
|---|---|---|---|
| 936da132 | 0.776 / 0.742 s, six rows accepted | 10.033 s, row 0 corrective search failed | 10.114 s, snapshot expired |
| 999a4780 | 1.937 / 1.750 s, six rows accepted | 10.019 s, row 0 corrective search failed | 10.081 s, snapshot expired |
| 9acdd3ff | 1.067 / 0.983 s, gripper reversal rejected | 10.002 s, row 0 corrective search failed | 10.115 s, gripper reversal rejected |

The parallel CPU tip sampler ran 780 forward-kinematics evaluations per accepted bimanual path in 0.123–0.127 ms median. CUDA took 0.194–0.200 ms, with maximum absolute difference below 2e-14. The stage is already small relative to complete planning. Larger independent candidate banks would constitute a different workload.

For the fine-tuned iteration-1000 Blaze policy, the clean repeat yielded p95 request times of 1.012 s alone, 1.063 s with the CPU planner, and 2.022 s with wide CUDA. All 16 measured policy chunks matched the policy-only outputs exactly. These were concurrent independent replays. They do not measure the path from observing the robot to Jetson acceptance.

Blaze read 8,448 ready bytes in 0.092 ms median and 0.183 ms p95. Synchronizing the preceding inference queue took 159 ms median, which is work that a dependent device-side planner would also have to wait for. Inter-process serialization, request handling and Jetson transfer were outside this readback timer. A direct same-buffer planner would need to demonstrate gains in the planning computation itself.

For the next optimization, profile the CPU corrective candidate loop on 999a4780, separating candidate counts, seed refinement, geometry checks and accepted-prefix selection. It spends roughly 1.68–1.85 s in IK plus retargeting across the two datasets. Compare future candidates against the stored exact decisions, then measure complete observation-to-accepted latency and missed handoffs before changing deployment.

## Implementations and timing boundaries

| Implementation | Work on the RTX | Work on CPU |
|---|---|---|
| Rust CPU | None for planning | Both arm solves, candidate selection, retargeting, trajectory preflight |
| Grouped CUDA | Double-precision seed refinement for global solves, with distinct initial, local and global batches | Generates batches, chooses candidates, runs local continuity solves and preflight |
| Wide CUDA | Generates and refines the original, 14 local and 64 global seeds together and selects a candidate on device | Tries the ordinary seed first, dispatches on failure, runs local continuity solves and preflight |

Rows are seeded from preceding solutions. Both CUDA variants consume host predictions and use the controller's numeric tolerances, limits and freshness budget. They change only global IK. CUDA work on the same graphics card as Blaze uses a separate API and context. A fused OpenCL planner, a Burn implementation and batching collision checks across independent paths are separate experiments.

For each capture and implementation the planner runner records six trials, two per process across three rounds. Reported warm medians use the second trial per capture per process. A process can already be warm from a preceding capture. Timer starts at the replay's planning entry and stops at workstation acceptance or rejection. It includes corrective IK, retries and preflight. Model loading, inference, networking, Jetson acceptance, servo time and motion duration are outside that timer. An expired snapshot is a failed result. Its elapsed time is a time to rejection.

In the contention experiment Blaze serves 16 fixed held-out requests after startup and warmup. Concurrent planning independently replays the three archived planning requests. The process overlap is estimated by observing flushed policy replies at 25 ms intervals and using client durations. It includes planner process setup and CPU phases. Reported p95 uses nearest rank (the maximum of 16). The readback experiment drains the inference queue before timing the blocking read of the actual final action tensor. Timing starts after synchronization and includes host vector allocation and OpenCL read overhead.

The separate tip-sampling experiment takes the measured starting joints and six accepted rows for both arms. It computes the same tip travel metric for each of 12 joint-space segments at 65 interpolation points per segment. The Rust CPU serial, Rayon segment-parallel and CUDA paths alternate order. Each mode has 50 timed repeats per round across three rounds per capture. Timing includes both arms, host packing, CUDA input/output copies and synchronization. The CUDA device and URDF stay resident. Results must match each segment of the CPU reference within 1e-9. This stage measures a sampled tip-speed quantity. A full clearance, swept-collision or trajectory acceptance decision requires additional work.

## Data

- [Tip-sampling results](../../temp/benchmarks/planner-comparison/results/tip-sampling-01/summary.csv) compare matched numerical results and synchronized timings.
- [Environment and provenance](../../temp/benchmarks/planner-comparison/results/environment.json) identifies policy, contract, frozen graph metadata, software binaries and device.
- [Planner comparison](../../temp/benchmarks/planner-comparison/results/planners.csv) contains one row per capture, dataset and implementation. Exact matches require the CPU reference decision detail, attempted prefix sizes and exact accepted joint and gripper rows on every matching trial.
- [Policy contention](../../temp/benchmarks/planner-comparison/results/contention.csv) contains request timings and process overlap. Each condition retains its per-request latency, model, action checksum, raw policy results and complete planner trials. The load-01 pilot overlapped a compiler build in some conditions. Use the clean repeat for decision-making.
- [Final action readback](../../temp/benchmarks/planner-comparison/results/readback.csv) separates queue drain from ready-to-read transfer. Per-observation measurements are in the corresponding readback run.
- Each planner run contains manifest.json with fixture and DLL SHA-256s, driver and OS, trials.jsonl with every native result, and summary.json with warm statistics. The idle-01 label means the runner generated no policy traffic. GPU initialization is included on first use. The three captures do not establish a population-wide tail latency.

## Reproduce

Use adjacent axol-controller and FsIK checkouts, a Windows x64 VS developer shell, the CUDA toolkit, and the archived captures. From the controller checkout:

```powershell
dotnet build benchmarks/Axol.Preflight.Replay -c Release
cargo build --manifest-path native/axol-backend/Cargo.toml --release --locked --features benchmark-cuda --target-dir benchmarks/Axol.Preflight.Replay/bin/gpu-build
cargo build --manifest-path native/axol-backend/Cargo.toml --release --locked --features benchmark-cuda --target-dir benchmarks/Axol.Preflight.Replay/bin/gpu-wide-build
$bench = "benchmarks/planner-comparison"
$results = "temp/benchmarks/planner-comparison/results"
$captures = "D:/s/diagnostics/axol-cycles"
python "$bench/compare.py" --captures $captures --gpu cuda --out "$results/new-grouped"
python "$bench/compare.py" --captures $captures --gpu cuda-wide --out "$results/new-wide"
$model = "D:/s/models/axol-cartesian-experiment"
$graph = "C:/s/repos/fsharness/temp/cosmos-policy-bakeoff/results/capture/blaze-policy-rust"
$bins = "D:/s/repos/rust-cosmos/target/release"
python "$bench/contention.py" --captures $captures --model $model --graph $graph --binaries $bins --out "$results/new-load"
$env:LIB = "$env:CUDA_PATH/lib/x64;$env:LIB"
cargo +1.95.0 build --manifest-path D:/s/repos/rust-cosmos/Cargo.toml --release --locked --features burn,action-readback-bench --example policy_readback
& "$bins/blaze_replay.exe" --backend blaze-opt --policy-bin "$bins/examples/policy_readback.exe" $model $graph "$results/new-readback" timing
cargo build --manifest-path D:/s/repos/FsIK/rust/Cargo.toml --release --locked --features cuda --example chunk_slopes
python "$bench/geometry.py" --trials "$results/new-wide/trials.jsonl" --captures $captures --binary D:/s/repos/FsIK/rust/target/release/examples/chunk_slopes.exe --out "$results/new-sampling"
python "$bench/report.py" "$results"
```

Use fresh output directories. The replay DLL beside the .NET binary must be the CPU build. Omit simultaneous builds, games and unrelated inference for contention measurements. The held-out policy runner starts a private loopback preview server.

The [GPU IK and retargeting follow-up](../Axol.Retarget.Grid/README.md) tests batching world-Z corrections and elbow hints together, including independent wrist FK and concurrent Cosmos serving.
