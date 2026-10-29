# Axol MathNet IK benchmark — 2026-10-05

Ran the production `Axol.Kinematics` library through BenchmarkDotNet 0.15.8 and a
deterministic Axol accuracy/stress corpus. No robot connection or physical movement.

Host: Intel Core Ultra 9 275HX, 24 logical cores, Windows 11, .NET SDK 10.0.401,
runtime .NET 10.0.12, X64 RyuJIT, MathNet managed provider. BenchmarkDotNet measured
separate optimized worker processes with one launch, five warmup and fifteen
measured iterations. It restored the original Balanced power plan after the run.
The report marks the F# harness host as DEBUG; measured generated jobs report the
optimized runtime separately. These are desktop measurements, not Jetson timings.

## Warm performance

| Operation | Mean | Median | Managed allocations / operation |
|---|---:|---:|---:|
| Left hand up 10 mm: one IK target | 0.133 ms | 0.134 ms | 0.840 MiB |
| Left hand up 50.8 mm: one IK target | 0.197 ms | 0.199 ms | 1.247 MiB |
| Right hand up 50.8 mm: one IK target | 0.124 ms | 0.123 ms | 0.835 MiB |
| Straight left arm up 50.8 mm: one IK target | 2.272 ms | 2.208 ms | 15.459 MiB |
| Left hand up 10 mm: complete F# timed path | 4.267 ms | 4.270 ms | 30.551 MiB |
| Left hand up 50.8 mm: complete F# timed path | 13.034 ms | 13.097 ms | 104.911 MiB |

The two-inch IK mean's 99.9% confidence interval is approximately 0.1895–0.2045 ms;
the full two-inch path interval is 12.646–13.423 ms. BenchmarkDotNet flagged multiple
modes in several timing distributions. One machine/launch is an initial baseline,
not a worst-case deadline guarantee or a definitive cross-machine comparison.

The separate short evaluation measured the first IK call at 26.161 ms. Its 300
reference trials had median 0.529 ms and p95 0.735 ms. That first-call measurement
includes first solver/SVD JIT costs, with URDF/FK setup already done. The longer
BenchmarkDotNet run includes additional warmup and optimized worker execution;
its means should not be treated as the same sampling protocol as the short run.

F# full-path timing includes sequential Cartesian IK waypoints and quintic retiming.
It excludes JSON/subprocess costs, Python path acceptance checks, SDK torso collision
checks, network, and physical motion. The prior numerical hardware pipeline took
about 23–25 seconds on the Jetson; this benchmark does not measure those stages.

## Accuracy and convergence

| Corpus | Solved | Interpretation |
|---|---:|---|
| Named endpoints | 6 / 6 | Both arms, small lifts, straight starts, unchanged pose |
| Local FK-generated targets | 800 / 800 | Targets within ±0.8 rad per joint of recorded legal poses |
| Full-range FK-generated targets | 120 / 200 | Seed and target sampled independently across model bounds |
| Constrained Cartesian probes | 58 / 108 | Both arms; three starts; six directions; three distances |
| Invalid inputs | 7 / 7 rejected | No malformed request accepted |
| Three-metre target | Rejected | No false success on distant request |

The 80 full-range failures are **known reachable** poses, because valid target
joints generated them using forward kinematics. The solver failed to converge from
the unrelated seeds. This limits general pose-to-pose IK reliability; the results
suggest broader seed/search strategies are needed before relying on it for arbitrary
workspace targets. They do not undermine the separately tested local translation cases.
The full-range group's p95 (including failures) was 81.232 ms.

The Cartesian group contains requests whose orientation/limits may prevent reaching
the requested point. Its 58/108 count is not an accuracy score on guaranteed-reachable
targets. No external obstacles or SDK torso collision checks are included in this corpus.

All **984 converged endpoints** passed independent NumPy matrix FK and strict joint
limits. Largest model position error: **0.009985 mm**; largest orientation error:
**0.003564°**. These are numerical model errors, not measured hardware accuracy.
The analytic Jacobian's largest centred-finite-difference discrepancy was 2.22e-10.

## Timed path checks

| Requested move | Generated samples | Motion duration | Independently validated |
|---|---:|---:|---|
| Left hand up 10 mm | 1,607 | 13.383 s | Yes |
| Left hand up 50.8 mm | 5,400 | 44.992 s | Yes |
| Right hand up 10 mm | 1,499 | 12.483 s | Yes |
| Right hand up 50.8 mm | 5,286 | 44.042 s | Yes |

All 13,792 samples passed independent start/bounds, fixed opposite arm, velocity,
acceleration, tip speed, Cartesian line/endpoint, orientation and cross-arm checks.
SDK torso collision checking remains a separate requirement before a robot plan
is accepted. No motor authority is granted by benchmark success.

The high transient allocation volume—about 105 MiB for a two-inch path—is a useful
optimization target even though the measured compute time is short. Cold/startup,
the external validation stages, and global convergence also warrant separate profiling.

## Reproduce and inspect

See [benchmarks/README.md](../benchmarks/README.md) for commands and methodology.
The benchmark uses fixed RNG seed 20261005 and the frozen read-only robot pose.
URDF SHA-256: `9451ddfb18721f2027b77430fcbc8935d4928d989e2faba21741cf7fed792664`.

Raw artifacts under `artifacts/ik-benchmarks/2026-10-05/`:

- `correctness/summary.json`, `cases.json`, `warm-trials.json`, four `*.path.json`
- `correctness/independent-validation.json`, including trajectory hashes
- `timing/results/BenchmarkRun-joined-2026-10-05-02-10-22-report-full-compressed.json`
- Matching BenchmarkDotNet CSV, Markdown and HTML reports

Sources for the harness: [BenchmarkDotNet statistics](https://benchmarkdotnet.org/articles/features/statistics.html),
[CLI](https://benchmarkdotnet.org/articles/guides/console-args.html),
[package](https://www.nuget.org/packages/BenchmarkDotNet/0.15.8).
