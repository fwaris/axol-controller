# Gripper surface clearance verification

2026-11-03, selected checkout `D:\s\repos\axol-controller`.

## Mesh oracle and retained prediction

The SDK `axol_jelly.urdf` collision STL vertices were transformed using their
collision origins and scales. The finger hulls include both prismatic travel
endpoints. The six hull vertex counts are 36, 39, 41 for each side. Geometry ID:
`b671d9f0ffdd49342019ab4b5882f5cf2cf6cbd7c923db82cfec72bd7ca72e01`.

For retained raw steps 0, 4, 18 and 31, hull minimum heights matched the original
SDK mesh extrema exactly (maximum error 0 m in the read-only Jetson check).
At step 18, left_finger_1 reaches **0.4373125534 m** at the predicted jaw opening,
or **0.4368551357 m** over all jaw travel. Both independent guards reject it
against the **0.461 m** surface minimum. The latter requires about **24.15 mm**
of upward correction, with a small numerical reserve.

F# bounded IK repaired all 32 retained waypoints, preserving the jaw commands and
meeting the 1 mm horizontal / 1° orientation / 30 mm upward limits. Regression
fixtures independently accept the corrected, smoothed, retimed stopping prefix
in Python and reject tampered repair bindings. Waypoint repair does not imply
that a whole raw chunk fits the existing motion window; the accepted route is
still independently validated and may be a prefix.

## Jetson live guard timing

Read-only computation, no motor or gripper enable/command. The candidate guard
checked a pair of joint rows (measured + next target) 1,000 times after 100 warmups.

| Statistic | Milliseconds |
|---|---:|
| First pair | 0.786 |
| p50 | 0.515 |
| p95 | 0.610 |
| p99 | 0.673 |
| Maximum | 0.757 |

This is incremental geometry-check time, not the duration of the entire servo
loop. The existing **50 ms** loop-gap watchdog is unchanged. Full trajectory and
recursive interval validation run in planning/acceptance workers, not the live
motor loop. Timing data: `temp/gripper-surface-jetson-benchmark.log`.

Real movement commissioning remains operator-controlled. Verify the tabletop
estimate in the robot's current lift frame before a supervised trial.

## Final validation and read-only rollout

- Full F# solution: **395 passed** (3 kinematics, 58 motion, 125 client, 209 controller).
- Full Python adapter suite: **349 passed**.
- Fantomas checks, Debug/Release app builds and benchmark consumer build passed.
- Windows retained-panel checks passed at 1000×730, 1199×730, 1200×940,
  1201×940, 1360×940, 1600×760 and 1880×1050, including guarded raw/corrected
  overlays, stable visual parents and reachable playback controls.
- Matching deployed hashes verified for tip_height.py, arm_server.py,
  task_executor.py, app_motion_bridge.py and preparation_geometry.json.
- Real read-only reconnect: all three display tiles live over H.265; Task Preview
  reports the first low raw pose and shows the numerical corrected route.
  No operator mode, task Start, arm Move or gripper initialization was invoked.

Logs: `temp/surface-fsharp-verified-suite.log`,
`temp/surface-python-passing-suite.log`, `temp/surface-windows-final-ui-tests.log`,
`temp/gripper-surface-deployment.log`.
