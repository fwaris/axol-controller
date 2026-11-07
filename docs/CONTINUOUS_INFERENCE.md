# Continuous inference and validated trajectory stitching

Continuous tasks predict while the robot executes. One inference request runs at a time; its next request captures fresh observations. A single latest unplanned prediction replaces older unplanned results. Validation is allowed to finish, and one independently validated successor waits for its robot-clock handoff. There is no accumulated action queue and no sampler/checkpoint change.

## Trajectory processing

The app-side F# `Axol.Motion` library projects model joints using the existing 10% range policy, preserves the raw values for inspection, and regularizes arm waypoints with a third-difference penalty starting at 0.01. Endpoint waypoints and grippers are preserved. The weight decreases until changes remain within two degrees per joint, five millimetres per hand tip, and native joint bounds; zero smoothing is the fallback.

Shared nonuniform waypoint clocks avoid stretching every edge to match the slowest edge. Quintic segments preserve position, velocity and acceleration continuity. A future join matches all three quantities from the currently executing trajectory, then reaches the time-aligned incoming reference. The app increases the join interval and reference timing when dynamics require it. The executed prefix contains ordered motion rather than only the first predicted waypoint; its last second retains an on-path stop. The maximum executable prefix remains 24 seconds, bounded further by its original 30-second observation lifetime and one-second reserve.

The robot independently reconstructs the reference, joining polynomial and stopping samples; checks the smoothing bounds and unchanged grippers; and retains its full trajectory, SDK collision, speed, contact, tracking and freshness checks. Changing samples or derivatives without updating their reference is rejected. Raw predictions never grant authority.

## Timing and bindings

Exposure-time measured state is interpolated from the robot's bounded pose history. Prediction phase is mapped through the retimed trajectory rather than by assuming 15 model frames execute each second. Each active/successor trajectory owns its observation; a newer capture cannot refresh an older trajectory's expiry.

The successor binds to the task, model, session/epoch, observation and exact parent plan. The adapter chooses a future handoff using observed validation time, verifies sufficient validated stopping horizon, and rechecks bindings and motion state at commitment. Late or invalid candidates leave the existing validated motion intact. Exhausting the buffer ends in hold; fresh valid predictions may continue under the original still-live Continuous intent. Stop, Freeze, session/mode changes, faults and authority expiry discard pending work and never automatically rearm. One chunk retains its single-move semantics.

Connect remains read-only. Current task limits remain 0.05 rad/s, 0.1 rad/s² and 0.01 m/s hand-tip speed, with existing gripper limits and stopping reserve. The configured remote deadline remains 500 ms by default; robot-local checks are unchanged. The app and adapter negotiate `continuity_version: 1`; an older adapter cannot silently select a different continuous execution policy.

## Diagnostics and verification

Setup → Advanced → Diagnostics / Copy diagnostics includes bounded exposure/prediction/validation/handoff/underrun events and authority failures. Large camera metadata processing runs off the UI dispatcher, and reference waypoint metadata is excluded from repeated arm telemetry. Camera and visualization parents remain stable.

Regression tests exercise latest-slot replacement without validation cancellation, moving handoffs through the real F# planner and independent adapter, altered trajectory rejection, changed parents, controlled buffer exhaustion, revoked authority, and UI inference state surviving handoffs.

`temp/continuous-replay.json` records an offline comparison using eight stored real predictions and their logged measured inputs. These replays use the simulation collision profile, not physical commissioning or the live SDK. The old six-second single-target routes and new ordered prefixes execute different motion, so their total jerk values are not directly comparable. Smoothness of actual handoffs is verified separately by boundary position/velocity/acceleration regressions. Hardware throughput and task success require an operator-supervised run.

## Desktop task submission

For One Chunk and Continuous, a matching desktop and adapter negotiate
`desktop_plan_version: 1`. After inference, the desktop opens an authenticated
task connection and gets the robot-issued planning context. The robot sets
the observation budget and, when moving, chooses the handoff against its
acknowledged parent. The desktop caches the fingerprinted collision profile,
plans locally, and uploads the compressed candidate once. Real Axol uploads
use the planner SSH connection, separate from arm commands and movement
authority. A trajectory-sized upload on the shared SSH connection produced a
650 ms gap between synthetic heartbeats on the remote link, beyond the 500 ms
default authority budget. With separate connections the largest gap in the same
test was 94 ms. The desktop log records the stage and reason when
context exchange, planning or submission fails.

The isolated robot worker validates the exact candidate against its original
request. Task submission grants no authority. The same acceptance and
commitment checks still apply to the observation, trajectory, current parent,
tracking, and stop reserve. Uploads that arrive after Stop, observation
replacement, or a changed handoff are discarded. A waiting continuation
requests a fresh prediction if its planning window expires. Pose and legacy
planning requests still use the reverse planner service.

The `validated` trace has `desktop_submission: true` for this path and
`app_roundtrip_seconds: 0` for the removed reverse callback. Its total time
includes the context exchange, desktop computation and upload, and
`robot_validation_seconds` reports the independent check separately.

## Planner startup and transfer timings

The reported validation duration spans robot worker startup/model preparation,
the app F# planning round trip, and independent robot validation. It excludes
vLLM inference, which has its own timer. SDK collision-model construction and
geometry export are cached per worker. Read-only connection now starts that
warmup, including SDK collision-checker compilation, ahead of task requests. Worker restart after cancellation discards caches
and pays startup again. Warmup grants no movement authority or motor enable.

Continuous servo arrays travel from the already validated robot worker to the
adapter as bounded little-endian float64 buffers. Request identity, array shape,
finite values, the 24-second maximum and all existing trajectory checks remain
required. This removes multi-megabyte JSON sample parsing from the motor event
loop. Preview publication keeps bounded 10 Hz geometry and excludes polynomial
reference data. A successor that cannot fit the current stopping horizon waits
in the latest-prediction slot; the accepted trajectory finishes in validated hold.

Diagnostics distinguish `planner_warmed`, `worker_seconds`,
`wire_decode_seconds`, `robot_model_seconds`, `app_roundtrip_seconds`, and
`robot_validation_seconds`. The app-round-trip timer includes F# planning and
request/response transport. The 50 ms local loop watchdog and configured remote
movement-authority budget continue to apply.

On 2026-11-03 a representative full-window JSON sample decode took 75–89 ms
on the Jetson, exceeding the 50 ms servo-gap budget. Equivalent binary numeric
views and finite checks took under 0.3 ms. Read-only deployment measured 13.4 s
of first-use model preparation plus 3.6 s of checker compilation. These resources
are retained per worker. Their initialization repeats after worker restart; each
chunk still incurs app planning/transport and independent robot validation.
An operator-started run subsequently measured a 4.744 s warm validation:
1.557 s app planning/transport, 3.160 s independent robot validation, 0.00444 s
binary decode and 0.000043 s cached robot model lookup. These are one observed
chunk's timings, not a latency percentile. See
`docs/benchmarks/planner-transfer-2026-11-03.json`.

The app accepts the same negotiated `range_margin_10pct_v1` correction metadata
for bounded hold-after-prefix plans and version-1 continuous plans, including
zero corrections. Unknown policies, incompatible continuity versions and invalid
correction counts still fail closed. A rejected successor (including a gripper
reversal that cannot be joined safely) leaves the current validated trajectory
and inference active. It does not revoke authority. Copy diagnostics includes
the task status and message as well as robot telemetry, so app-side response
failures remain visible even when the final robot status just reports Stop.

## Body-clearance limited continuations

Continuous planning now reports the first unsafe geometry sample and rebuilds a
shorter, fully stopped trajectory before that point. This applies to SDK body
clearance, cross-arm, modeled-table and gripper-surface failures. The rebuilt
join, complete path, dynamics and stopping segment are validated again, followed
by the adapter's independent checks. An unsafe measured start or an invalid join
is rejected; shortening never skips it. No clearance threshold, speed, tracking,
freshness or movement-authority budget changes.

Diagnostics record `geometry_prefix` with requested/accepted durations, the first
unsafe sample time and the original rejection reason. Inference keeps using fresh
observations; future unsafe actions are not authorized by an accepted prefix.

A replay of the reported held pose and recent prediction originally rejected
base/right_fingers at 23.969 mm against the F# 24.002 mm boundary. The held pose
itself was clear (SDK distance 44.192 mm). The corrected planner accepted a
5.3-second stopping prefix in place of the 12-second candidate. Independent SDK
acceptance checked all 637 samples; minimum base/right_fingers distance was
27.845 mm. The SDK's configured 25 mm floor retains its existing 1 mm numerical
allowance (24 mm acceptance minimum); F# retains its additional 2 µm buffer.
This is offline/read-only verification, not a physical commissioning trial.

Replay fixture: `tests/Axol.Motion.Tests/clearance-prefix-request.json`.
Local reports: `temp/clearance-candidate-before.log`,
`temp/clearance-candidate-after.log`, `temp/clearance-prefix-sdk-acceptance.log`.

Verification for this fix: 398 F# tests passed in the sequential full solution
run; all 349 Python adapter tests passed. Fantomas and the benchmark consumer
build passed. The initial parallel run had one camera timing test failure; the
isolated rerun and subsequent complete sequential run both passed. The real SDK
accepted the offline prefix without enabling hardware. Matching task-executor
source was verified after reconnecting read-only. Reports:
`temp/collision-prefix-fsharp-serial-suite.log`,
`temp/collision-prefix-python-suite.log`, `temp/collision-prefix-deployment.log`.


## Cartesian table retargeting with elbows up

When scene height clearance is enabled, explicitly started tasks use
`cartesian_table_retarget_v2`. The operator-approved maximum upward hand
correction is 200 mm. The order is:

1. Convert the unchanged native joint prediction to Cartesian hand poses.
2. Raise each hand only by the smallest amount required for its complete SDK
   gripper/finger surfaces to clear the scene floor, plus a 2 mm numerical reserve.
   Preserve horizontal position within 1 mm and orientation within 1 degree.
3. Hold those corrected hand targets fixed while solving the redundant arm joints
   for elbow clearance. Search native robot joint branches, including elbow-plane
   and wrist-roll alternatives; no human anatomy limits are added.
4. Retime and check the entire route, handoff and stopping reserve independently
   on the app and robot before accepting execution.

The floor is still the operator's tabletop estimate + 10 mm. The 2 mm numerical
reserve replaces the previous retargeter's extra 8 mm settling target; it does
not change the configured floor, the local measured/next-target guards, tracking
limits, or authority budget. Raising the hands farther just to simplify elbow IK
is not permitted. Safe native predictions remain unchanged, including jaw order.
The independent Python verifier reconstructs the minimum Cartesian correction;
it does no IK search and rejects arbitrary additional lifting or incompatible
policy versions.

If only an ordered prefix passes, execute that validated prefix and use fresh
observations. A partial Cartesian approach blends the current measured (or
acknowledged handoff) pose toward the first prediction, then projects that actual
partial target above the floor. It no longer rejects a short approach because an
unexecuted full endpoint needs too much lift. Such partial approaches retain the
committed jaws. The first infeasible target is never skipped. Retargeting remains
bounded to four seconds outside UI and servo loops; completed prefixes are retained
when that budget is reached. `surface_repair.limited_by` records the limiting
stage. Unreachable hand targets and failed elbow posture searches have distinct
failure messages. Requests without this policy retain their original 30 mm repair.

The retained November 7 follow-up prediction placed a right finger at 0.4150 m
against the 0.580 m minimum. The old 150 mm policy rejected it immediately. The
sequential policy uses approximately 167 mm at that hand and produces a validated
8.6-second route with protected surfaces above 0.5812 m. This is a replay of guarded
progress, not evidence of completed manipulation. The earlier 32-step fixture and
continuous handoff tests remain in the regression suite.

This adapts Cartesian height and elbow posture to a scene. It does not infer a
camera/table coordinate transform, object contact height or horizontal calibration
from the training data. Raw predictions remain available for inspection. If three
consecutive desktop plans fail while holding, the actual reason stays visible and
a fresh explicit Start is required.

Preview includes a translucent tabletop plane at the configured height. With a
measured footprint it uses those edges. Otherwise its edges are display reference
extents labeled as a height reference, not an independently measured collision
footprint. Preview is read-only and Start replans from fresh observations.

The installed Jetson SDK also accepted the follow-up replay in an isolated,
motor-free audit: 11.51 s cold validation and 0.267–0.268 s for three warm repeats.
Model construction took 5.20 s. These are checker timings, separate from the
approximately 0.8 s desktop replay and 8.6 s planned movement.
