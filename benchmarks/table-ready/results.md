# VR Ready to splayed Table Ready benchmark

The recorded move used the clear-scene override and no tabletop. The Jetson ran its installed SDK 0.2.48 numerical validator. The benchmark sent no motion commands.

A projected total adds workstation search and retiming, median warm Jetson acceptance, scheduled motion, and the mandatory 0.2 s per intermediate hold. It excludes network and UI latency, workstation production packaging, cold initialization, and extra time for physical settling. All times below are seconds.

## Decision

Advance the direct scalar Ruckig trajectory to a supervised tracking trial. Compare against tuned direct TOPP-RA under the prespecified one-second tie rule. Route search adds little on this unobstructed transition. The current controller still uses its existing quintic clock.

- At 0.015 rad/s, projected totals are 160.29 s for Ruckig, 160.69 s for tuned TOPP-RA, and 296.17 s for quintic. Ruckig reduces scheduled motion by 45.9%.
- At 0.020 rad/s, projected totals are 119.70 s for Ruckig, 119.79 s for tuned TOPP-RA, and 222.25 s for quintic. Ruckig reduces scheduled motion by 46.1%.

## Elbow limit 0.015 rad/s

| Candidate | Plan p50 / p95 | Jetson | Motion | Holds | Total | SDK margin mm | Peak acceleration | Peak jerk |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| direct / ruckig | 0.018 / 0.019 | 3.91 | 156.17 | 1 | 160.29 | 9.25 | 0.02722 | 0.05000 |
| RRT + direct shortcut / ruckig | 0.085 / 0.095 | 3.91 | 156.17 | 1 | 160.36 | 9.25 | 0.02722 | 0.05000 |
| direct / toppra-smooth-tuned | 0.051 / 0.051 | 3.82 | 156.62 | 1 | 160.69 | 9.25 | 0.01487 | 0.04946 |
| direct / toppra-smooth | 0.052 / 0.053 | 3.89 | 158.62 | 1 | 162.76 | 9.25 | 0.00747 | 0.02483 |
| rrt-raw-best-seed-21 | 0.071 / — | 4.35 | 174.78 | 7 | 180.60 | 9.25 | 0.02721 | 0.04997 |
| gpu-polyline-ruckig | 0.632 / 0.672 | 4.65 | 188.03 | 30 | 199.32 | 9.25 | 0.02722 | 0.04999 |
| archived / blend-toppra | 0.099 / 0.100 | 5.90 | 238.11 | 1 | 244.31 | 9.22 | 0.02488 | 0.02489 |
| archived / ruckig | 0.031 / 0.031 | 6.33 | 256.52 | 9 | 264.68 | 9.22 | 0.04985 | 0.05000 |
| archived / toppra-smooth-tuned | 0.113 / 0.120 | 6.33 | 258.11 | 9 | 266.35 | 9.22 | 0.04957 | 0.04957 |
| archived / toppra-smooth | 0.108 / 0.129 | 6.61 | 268.11 | 9 | 276.63 | 9.22 | 0.02489 | 0.04978 |
| direct / quintic | 0.155 / 0.156 | 7.12 | 288.70 | 1 | 296.17 | 9.25 | 0.00032 | 0.00002 |
| direct / toppra | 0.051 / 0.064 | — | 154.58 | 1 | — | — | 0.04987 | 3.48001 |
| archived / quintic | 0.316 / 0.319 | — | 470.51 | 9 | — | — | 0.02754 | 0.05058 |
| archived / toppra | 0.100 / 0.104 | — | 247.94 | 9 | — | — | 0.04998 | 4.43675 |
| gpu-native | 0.562 / 0.603 | — | 168.22 | 0 | — | — | 0.02403 | 4.94385 |

## Elbow limit 0.020 rad/s

| Candidate | Plan p50 / p95 | Jetson | Motion | Holds | Total | SDK margin mm | Peak acceleration | Peak jerk |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| direct / ruckig | 0.009 / 0.009 | 2.94 | 116.75 | 0 | 119.70 | 9.25 | 0.03148 | 0.04999 |
| RRT + direct shortcut / ruckig | 0.076 / 0.085 | 2.94 | 116.75 | 0 | 119.77 | 9.25 | 0.03148 | 0.04999 |
| direct / toppra-smooth-tuned | 0.018 / 0.019 | 2.93 | 116.84 | 0 | 119.79 | 9.25 | 0.02243 | 0.04971 |
| direct / toppra-smooth | 0.019 / 0.019 | 2.94 | 117.96 | 0 | 120.92 | 9.25 | 0.00996 | 0.02207 |
| rrt-raw-best-seed-15 | 0.071 / — | 3.52 | 140.27 | 7 | 145.25 | 9.25 | 0.03148 | 0.04999 |
| gpu-polyline-ruckig | 0.655 / 0.674 | 3.88 | 155.00 | 30 | 165.53 | 9.25 | 0.03148 | 0.05000 |
| archived / blend-toppra | 0.093 / 0.096 | 4.96 | 200.34 | 1 | 205.60 | 9.22 | 0.02488 | 0.02490 |
| direct / quintic | 0.129 / 0.143 | 5.38 | 216.53 | 1 | 222.25 | 9.25 | 0.00057 | 0.00005 |
| archived / ruckig | 0.029 / 0.031 | 5.40 | 218.37 | 9 | 225.59 | 9.22 | 0.04985 | 0.04999 |
| archived / toppra-smooth-tuned | 0.103 / 0.108 | 5.45 | 219.82 | 9 | 227.17 | 9.22 | 0.04957 | 0.04958 |
| archived / toppra-smooth | 0.103 / 0.139 | 5.69 | 229.82 | 9 | 237.42 | 9.22 | 0.02489 | 0.04978 |
| direct / toppra | 0.019 / 0.020 | — | 115.94 | 0 | — | — | 0.04433 | 3.28544 |
| archived / quintic | 0.237 / 0.240 | — | 398.34 | 9 | — | — | 0.02754 | 0.05058 |
| archived / toppra | 0.102 / 0.103 | — | 209.66 | 9 | — | — | 0.04999 | 4.43675 |
| gpu-native | 0.570 / 0.589 | — | 125.73 | 0 | — | — | 0.03090 | 4.11987 |

## Search and timing details

- cuRobo at 0.015 rad/s returned 30/30 native solutions. Its first solver construction plus search took 39.86 s. Subsequent synchronized search p50/p95 was 0.562/0.603 s. Previously compiled kernels were available. Native samples exceeded the experimental jerk ceiling. At 0.015 rad/s they also required a stage boundary. The converted GPU polyline was independently retimed and validated.
- cuRobo at 0.020 rad/s returned 30/30 native solutions. Its first solver construction plus search took 0.78 s. Subsequent synchronized search p50/p95 was 0.570/0.589 s. Previously compiled kernels were available. Native samples exceeded the experimental jerk ceiling. At 0.015 rad/s they also required a stage boundary. The converted GPU polyline was independently retimed and validated.
- RRT-Connect found 30/30 exact routes. All 30 admitted the same direct shortcut. Raw search p50/p95 was 0.049/0.058 s. Combined route-search and retimer percentiles are additive estimates from separate timings.

Three production F# runs on the live profile reproduced 34,645 and 25,985 samples. Median full planner times at 0.015 and 0.020 rad/s were 0.737 s and 0.368 s. The three deterministic retimer trials give a descriptive p95.

The SDK margin is the smallest clearance above the specific pair’s rejection threshold across all samples. Acceleration is in rad/s² and jerk is in rad/s³. A missing total means the candidate failed a benchmark requirement or the SDK check. All per-run values and statuses are in measurements.json.

The direct shortcut and the direct Ruckig run produce the same trajectory and share its SDK receipt. Raw RRT rows show the quickest schedule out of 30 seeds and the planning time for that individual seed. Only the shortest raw schedule at each speed was submitted to the SDK.
