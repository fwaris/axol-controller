# Workstation Rust preflight migration

## Parallel CPU restarts and Intel NPU trial

The workstation backend shares a bounded Rayon CPU pool across IK requests. The initial measured or preceding-row seed runs synchronously. If that seed fails, independent local restarts run concurrently and their results are reduced in seed order. Global restarts run in bounded groups with the same earliest-success rule. Each worker owns its numerical scratch. Waypoint order and bimanual path acceptance remain sequential. Pool size follows available CPU parallelism, subtracting two logical processors and capping at eight workers. The backend uses serial IK on small machines or if pool creation fails.

Release results on the same Windows laptop, with two trials per build. Elapsed times include IK, retargeting, prefix selection and workstation validation. The trials used recorded observations with fresh replay clocks. They exclude policy inference, network transit, Jetson validation and robot movement.

| Capture | Serial trials (s) | Parallel CPU trials (s) | Decision in every trial |
|---|---|---|---|
| 936da132 | 2.299 / 1.728 | 1.399 / 0.892 | Accepted six rows |
| 999a4780 | 4.005 / 4.030 | 2.131 / 2.159 | Accepted six rows |
| 9acdd3ff | 3.003 / 2.598 | 1.422 / 1.228 | Rejected the gripper reversal after checking 6, 3, 2 and 1 rows |

Exact serial/parallel result comparison covered all 1,214 frozen IK targets and a bounded local failure, including joint vectors, residuals and iteration counts. The six controller solved-chunk tests passed with this backend. Both the controller and its sibling FsIK Rust source are required to reproduce the build.

The separate offline learned-seed experiment ran three times on the same 608 left-arm targets with eight CPU restart workers. OpenVINO reported execution on Intel NPU.0 for NPU trials. Each mode solved 583 targets. Median of the three full-corpus times was 559.0 ms for ordinary parallel IK, 522.6 ms with CPU seed inference, and 636.5 ms with NPU seed inference. Median of the three hard-case p95 latencies was 13.18, 15.84 and 16.26 ms respectively. Both learned modes changed 71 successful joint vectors. The live planner uses ordinary double-precision CPU IK. No NVIDIA backend participated.

To reproduce the NPU comparison, build the FsIK Rust example named `seed_bridge` in Release mode, set `FSIK_SEED_BENCH_WORKERS=8`, and run `rust/benchmarks/seed_model.py` in the OpenVINO benchmark environment. Its report is `artifacts/npu-report-parallel.json`. The controller replay command below uses the same three capture directories.

## Current workstation routing

The live Cartesian Cosmos solved-joint route calls the packaged Rust executable directly for retiming and numerical admission. The controller checks the returned path against scene and SDK geometry before submission. Ordinary holds, joint steps, saved targets, rest, hand translations, and joint-only display previews also have native workstation checks. Each path preserves cancellation through the controller. VR Ready and Table Ready preparation, recovery, and legacy desktop task trajectories still use the independent Python desktop validator. A full installation still needs Python.

With the configured workstation interpreter set to a nonexistent executable, two offline replays per capture produced the following results. These times cover IK, candidate selection and workstation preflight. They exclude inference, transport and Jetson validation.

| Capture | Trial 1 | Trial 2 | Result in both |
|---|---:|---:|---|
| 936da132 | 2.582 s | 2.172 s | Accepted six rows |
| 999a4780 | 4.337 s | 3.990 s | Accepted six rows |
| 9acdd3ff | 2.726 s | 2.705 s | Rejected the 6-, 3-, 2- and 1-row candidates because the join would skip a gripper reversal |

## Earlier December 9 offline replay

That build used Rust for swept capsule-pair and capsule-to-box checks on solved joint trajectories. The operator's loopback policy playback server also runs in Rust. The live candidate builder and independent desktop-plan validator called the Python preflight worker. That build required the matching workstation Python environment for motion planning.

The replay used the three captured Table Ready observations from run `935bb6cd-4cd8-4b8b-a0fa-fda978beff38`, the recorded SDK profile and Rust IK. Each trial used a new local planning clock and the recorded observation and delivery budgets. The solver and candidate reduction order were the same as in the controller. No inference server, transport, hardware, or actuation participated. The first and second trials were run in sequence on the same workstation process. These two trials are diagnostic and do not establish a latency percentile.

| Observation | Historical workstation trajectory stage | Replay 1 | Replay 2 | IK during replay 2 | Rows checked | Replay outcome |
|---|---:|---:|---:|---:|---|---|
| `936da132` | 2.233 s | 2.595 s | 1.878 s | 1.452 s | 6 | Accepted six |
| `999a4780` | 6.800 s | 3.624 s | 4.491 s | 4.054 s | 6 | Accepted six with a fresh replay clock |
| `9acdd3ff` | 3.788 s | 3.766 s | 4.107 s | 2.819 s | 6, 3, 2, 1 | Rejected each prefix for skipping a gripper reversal |

The slow historical request spent 90% of the second replay in IK, including retargeting and edge checks inside the solver. The remaining 0.437 s includes preflight, serialization and the SDK collision check. Historical diagnostics recorded only the aggregate trajectory stage. Differences in observation age, scheduling and deadline origin prevent attributing a historical speedup to this change.

Run the same offline comparison from the controller checkout with one or more recorded cycle directories.

```powershell
dotnet run -c Release --project benchmarks/Axol.Preflight.Replay -- D:/s/diagnostics/axol-cycles/999a4780-e948-471c-a258-c9b5e1699ffe
```

## Verification boundary

The SDK fixture comparison checks the decision, first failing sample, part names, required distance and computed separation against the existing per-sample implementation. Packaged preview verification exercises loading a synthetic segment, early completion rejection, successful playback, plan replacement and stale completion rejection.

Full Python-free workstation planning, isolated end-to-end runs over both transports and deadline-aware prefix selection remain outstanding. The current build preserves the existing deadline behavior.
