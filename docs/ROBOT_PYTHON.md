# Robot Python adapter

Numerical route planning lives in the app's `src/Axol.Motion` F# library. Python
remains the robot-side SDK, execution, independent validation and session boundary.
Real connections reuse the installed SDK interpreter. Local Python is needed on
the PC for Simulation and adapter tests.

## Production modules

| Module | Responsibility |
| --- | --- |
| `planning_worker.py` | Isolated authenticated bridge to the app's planner; bounded JSON worker protocol, cancellation and request identities |
| `app_motion_bridge.py` | Compressed planning transport and independent acceptance of returned trajectories |
| `app_motion_model.py` | Read-only export of URDF, collision model and model/profile identities |
| `arm_model.py` | Shared arm limits, finite vectors, URDF FK and measured-boundary allowance |
| `arm_validation.py` | Independent translation-path and reset-recovery validation |
| `preparation_geometry.py`, `preparation_kinematics.py` | Full-link/open-gripper envelopes, batched FK, measurement references and swept-geometry checks |
| `sdk_collision.py`, `sdk_reset.py` | Installed-SDK collision acceptance, settled rest-target/configuration inputs and reset playback guards |
| `native_actions.py` | Native arm/gripper channel order, input bounds and table validation |
| `task_trajectory.py` | Runtime trajectory sampling, dynamics checks and on-path braking |
| `arm_server.py`, `task_executor.py`, `preparation.py` | Hardware ownership, execution state machines, reviewed Starts, task handoffs and positioning |
| `arm_authority.py`, `arm_interlock.py` | Remote authority deadlines, session/epoch binding and robot-local interlocks |
| `adapter.py`, `video_server.py`, `session.py` | Base SDK integration, camera capture and exclusive session/service lifecycle |

The worker requires authenticated app-planner configuration. Missing configuration,
transport failure or an invalid result returns failure; no Python IK, route search,
retiming or alternative solver is loaded. The worker imports no motor drivers.
SDK startup settling remains only to obtain the configured baseline target.

The obsolete `arm_planner.py`, `preparation_planner.py`, `policy_trial.py`,
`task_planner.py` and `task_visualization.py` generators have been removed. The
deployed bundle contains 23 interpreted/model/license assets; it no longer embeds
or uploads the legacy Linux ARM64 MathNet planner executable. The standalone
`Axol.MathNetPlanner` solution project remains available for offline comparisons.
Session ownership checks still recognize old `arm_planner.py` processes so an
older orphan cannot evade teardown checks.

## Execution and acceptance contract

Execution remains robot-local at 120 Hz, through the existing SDK controller.
The 500 ms remote authority budget, 50 ms servo-gap guard, 100 ms arm-feedback
freshness, 2° tracking threshold, SDK 150 ms watchdog, collision floors, contact
checks, base interlocks, explicit enable/review/Start and retained hold are unchanged.
See [arm control](ARM_CONTROLLER.md#independent-remote-arm-authority) and
[task preparation](TASK_PREPARATION.md).

The bridge normalizes an omitted optional task `start_at` to explicit null after
validation, preserving the existing executor contract. No execution state-machine
change is needed. The current acceptance check still rejects moving-start task
joins when its stationary-entry acceleration gate fails; this cleanup does not
relax that gate. Numerical C2 and executor handoff unit fixtures are kept separate
from acceptance tests, which assert that rejection.

## Tests and simulation

`robot/tests/app_planner_fixture.py` starts the numerical-only
`tests/Axol.Motion.TestHost` executable. It uses the actual F# library and
authenticated protocol. General integration cases go through independent Python
acceptance. Explicit numerical/executor unit fixtures can request raw F# curves;
they never open motor interfaces or grant hardware authority. This replaces
tests which previously executed the deleted Python planner implementations.

`scripts/Start-Controller.ps1 -Simulation` now uses the app-owned simulation
session, including its F# host and local simulator workers. Connect and shutdown
retain the same ownership/disarmed behavior as the app's Simulation mode.

Run the full F# solution and Python adapter suites, Fantomas and the benchmark
consumer build as described in [the README](../README.md#development-simulation-and-tests).


## Cleanup verification

The 2026-11-01 cleanup passed all 213 Python tests and 222 F# Release tests,
including 103 Windows UI tests. Fantomas, Python compilation, the benchmark
consumer build and simulation-launcher parsing passed. Source comparisons
verified the five hardware/execution state-machine classes and retained core
validation/braking logic; base, remote-authority, interlock and video modules
remained unchanged. Test fixtures use F# curves rather than the removed generators.
