# Axol IK benchmarks

This suite benchmarks the production `FsIK` library. It never opens a
robot connection or imports a motor driver. BenchmarkDotNet 0.15.8 supplies process
isolation, warmups, timing statistics, and managed allocation/GC measurements.

Run from `C:\s\repos\axol-controller` with the .NET 10 SDK:

```powershell
dotnet run --project benchmarks/Axol.Ik.Benchmarks -c Release -- --evaluate artifacts/ik-benchmarks/latest/correctness
.venv/Scripts/python.exe benchmarks/Axol.Ik.Benchmarks/validate.py artifacts/ik-benchmarks/latest/correctness
dotnet run --project benchmarks/Axol.Ik.Benchmarks -c Release -- --filter '*' --join --exporters JSON CSV GitHub --artifacts artifacts/ik-benchmarks/latest/timing
```

The first command is a deterministic accuracy/stress evaluation. The second checks
every converged endpoint and every timed trajectory sample with the independent
NumPy URDF model. The third is a dedicated performance run. Keep other heavy local
work idle for performance comparisons. BenchmarkDotNet's default warm runs report
iteration averages, not worst-case real-time deadlines. They include garbage
collection and managed allocations, but exclude model loading and fixture setup.

The timing jobs use one launch, five warmup iterations and fifteen measured
iterations. Increase launch/iteration counts with BenchmarkDotNet job configuration
for more rigorous cross-machine comparisons. Its CLI accepts filters such as
`--filter '*PathBenchmarks*'`; `--help` lists supported options. First-call latency
in the evaluation includes first IK/SVD JIT costs; it excludes process startup and
the earlier URDF/FK setup. It is separate from warmed BenchmarkDotNet measurements.

## Cases

| Group | Cases | Meaning |
|---|---:|---|
| Named endpoints | 6 | Recorded left/right upward moves, straight-arm starts, unchanged pose |
| Local reachable targets | 800 | FK targets within ±0.8 rad per joint of recorded legal poses |
| Wide reachable targets | 200 | Seed and target joints sampled independently across strict URDF bounds |
| Cartesian probes | 108 | Both arms, three starts, six directions, 10/25.4/50.8 mm, orientation held |
| Invalid inputs | 7 | Joint count, NaN values, non-unit rotation, illegal seed, invalid options |
| Distant unreachable request | 1 | Three-metre upward target |
| Jacobian check | 4 starts | Analytic derivative vs centred finite differences, including straight arms |
| Timed trajectories | 4 | Both hands upward 10 mm and 50.8 mm, other arm stationary |

The random fixture seed is `20261005`. The measured pose is frozen from the
read-only 2026-10-05 hardware check, with the approved 0.2° encoder allowance
projected to legal bounds. The benchmark includes the canonical URDF and pose
as output content. `AXOL_BENCH_MODEL` and `AXOL_BENCH_POSE` can override them.

Wide targets are known reachable because they are generated with FK from legal
joint vectors. A solver rejection in this group is a convergence failure, not a
proof of unreachability. These vectors are not checked for physical collision.
Cartesian probes include constrained poses that may be unreachable; their raw
success count is reported separately and is not a reachable-target accuracy score.

The evaluation writes all outcomes, not just successes, and returns nonzero if
named cases, warm reference trials, malformed/distant rejection checks, Jacobian
checks or the four required trajectories fail. The random groups are stress
measurements: their convergence counts remain visible even when those gates pass.

## Independent checks and limits

Endpoint checking compares Python matrix FK with the F# target quaternion/position
at 0.01 mm and 0.0001 rad tolerances, plus strict joint bounds. Whole-path validation
checks start identity, fixed opposite arm, joint speed/acceleration, tip speed,
straight-line/endpoint error, orientation and conservative cross-arm clearance.

Full path benchmarks include Cartesian waypoint solving and quintic retiming. They
exclude subprocess/JSON costs, Python acceptance checks, SDK torso collision
compilation/checking, SSH, cameras, and physical tracking. A millisecond F# path
time therefore does not equal the app's end-to-end plan latency on the Jetson.

BenchmarkDotNet is a general .NET performance harness, not a universal robotics
quality score. Results are tied to this Axol URDF, fixture, tolerances, .NET runtime,
numerical provider, and host machine. Use the same data for future solver comparisons.

Reports: `docs/IK_BENCHMARK_RESULTS.md` and the raw JSON/CSV/Markdown files under
`artifacts/ik-benchmarks/`. Generated artifacts are ignored by Git.
