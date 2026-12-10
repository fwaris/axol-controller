# Continuous inference and validated trajectory stitching

## Avoiding gaps between Cartesian chunks

The November 9 supervised run accepted trajectories but repeatedly held between
them. Its 7.1–7.9-second planning/acceptance time was multiplied by 1.5 when
choosing a handoff. After another roughly 1.5 seconds of inference, that estimate
could not fit the initial 12-second trajectory. Context exchange waited until
the parent stopped, then rejected the old exposure pose as changed.

Handoff scheduling now uses the measured planning/acceptance time plus the larger
of 750 ms or 15% as scheduling reserve. This is an estimate, never permission to
accept a late trajectory: parent identity, handoff time, freshness, tracking and
movement authority are rechecked as before. A missed window retains the validated
stop and requests fresh observations in hold, without waiting on an obsolete
prediction. A scheduled successor is committed before collecting its next input.
The first Cartesian continuous route requests at least an 18-second horizon;
joint-action tasks retain their existing horizon policy. Actual duration
can be shorter due to the reference endpoint, geometry or observation lifetime.
No trajectory is extended beyond its validated path or original expiry.

Offline replay of consecutive retained cup predictions produced a 17.3-second
moving successor, with zero position/velocity/acceleration mismatch at its initial
boundary. Independent Python polynomial/tool/dynamics checks passed; the real SDK
collision solver was unavailable in that local audit, while F# geometry validation
passed. Net hand displacement was about 10–11 mm in this segment. This verifies
the joining behavior, not completion of the cup task or physical smoothness.
The raw successor's translation polyline is approximately 387 mm for the left
hand and 422 mm for the right, although its first-to-last displacements are only
55 mm and 84 mm. Prediction oscillation therefore remains a separate source of
slow net progress under the existing speed limits; the scheduling change does
not increase those limits or relax Cartesian target tolerances.

## Desktop planning startup and transfer timing

The November 9 cup run repeatedly predicted without moving. Its first desktop
context request arrived before the robot's 30.5-second read-only validator warm-up
finished. Later desktop uploads closed at their fixed 12-second deadline. Offline
replay of that run's first retained Cartesian prediction took 11.1–11.5 seconds
on this PC before delivery, leaving little allowance for serialization and jitter.

The adapter now returns an observation retry while warming, obtaining a new
camera/pose observation afterward instead of running inference against an
unready validator. Warm-up failures are reported explicitly. Continuous IK
uses a two-second search budget and retains only its contiguous solved prefix;
Preview and One chunk retain eight seconds. That same recorded input took
5.2–5.3 seconds in the initial offline comparison. Eight retained Cartesian
cup-task predictions then all planned successfully in 5.25–5.32 seconds, each
retaining a contiguous 29–30-target prefix. These are offline measurements, not
network latency percentiles or evidence of manipulation success.

Desktop trajectory transfer has a separate negotiated allowance of at most
20 seconds, shortened to the remaining observation lifetime. Both endpoints
enforce it; cancellation, identity, freshness and complete trajectory validation
still apply. It does not change the 500 ms movement-authority budget or any
robot-local deadline. Three stationary context/planning/upload failures stop
retrying and show the actual cause rather than infer indefinitely.

Default-level rolling logs record context exchange, model loading, trajectory
planning and upload separately. Robot diagnostics include transfer failures and
authority packet arrival gaps alongside UI snapshot age, allowing transport
jitter to be distinguished from stale operator input. Logs exclude camera
pixels, instructions and credentials.

Cartesian policies now use this same pipeline when the server advertises
`continuous_v1` and the adapter negotiates `cartesian_continuity_version: 1`.
Fixed observation-anchored tool targets are resolved near the measured/committed
posture before entering the joint-trajectory planner. No extra joint smoothing
may exceed the Cartesian target audit. Both implementations validate corrected
waypoints and the complete C2 handoff/stopping path. See
[Cartesian policy](CARTESIAN_POLICY.md) for the contract, rollout and rollback.

## Fresh observations after initialization

Tasks negotiate `observation_retry_version: 1`. Inputs must have been exposed
after that explicit task Start, so frames exposed during gripper initialization
are not used. Joint-history lookup uses the closest sensor timestamps even if
feedback was polled out of timestamp order. The existing 100 ms interpolation
gap and 50 ms nearest-sample bounds are unchanged.

If only this exposure/pose match is unavailable, the adapter reports
`task_observation_retry` and the app captures a fresh frame set after 200 ms.
The rejected frame never enters inference. Both One chunk and Continuous retain
their current intent; a committed trajectory and its validated stop remain
unchanged. This is not rearming: faults, stale arm feedback, camera identity
changes, authority loss, Stop, Freeze and the task time limit still revoke or
stop execution through their existing paths. Legacy clients retain their old
rejection behavior until the retry protocol is explicitly negotiated.

Structured diagnostics include a reason code, capture age, actual sample gap,
distances to surrounding feedback and history size. A persistent matching failure
at the task deadline keeps that reason in the visible error. These fields use
the existing bounded rolling logs; no image payloads or credentials are logged.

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
`cartesian_table_retarget_v3`. The operator-approved maximum upward hand
correction is 200 mm. The order is:

1. Convert the unchanged native joint prediction to Cartesian hand poses.
2. Raise each hand only by the smallest amount required for its complete SDK
   gripper/finger surfaces to clear the scene floor, plus a 2 mm numerical reserve.
   Preserve horizontal position within 1 mm and orientation within 1 degree.
3. Search redundant arm joints for elbow clearance at that hand height. If no
   solution is found, search progressively higher hand targets up to the same
   200 mm total lift. Try 10 mm increments and refine the first successful
   interval to 2 mm where time permits. Prefer the smallest validated lift;
   horizontal targets, orientation and jaw ordering remain constrained.
   Search native robot joint branches, including elbow-plane and wrist-roll
   alternatives; no human anatomy limits are added.
4. Retime and check the entire route, handoff and stopping reserve independently
   on the app and robot before accepting execution.

The floor is still the operator's tabletop estimate + 10 mm. The 2 mm numerical
reserve replaces the previous retargeter's extra 8 mm settling target; it does
not change the configured floor, the local measured/next-target guards, tracking
limits, or authority budget. Safe native predictions remain unchanged, including
jaw order. The independent Python verifier checks each declared hand lift against
the minimum finger correction, the 200 mm cap, horizontal/orientation bounds,
elbow height and jaw order. It does no IK or optimality search; minimality is the
bounded planner's preference, not an independent proof of a global optimum.
Missing, incompatible or altered repair metadata fails closed. Matching v3 app
and adapter builds are required.

If only an ordered prefix passes, execute that validated prefix and use fresh
observations. A partial Cartesian approach blends the current measured (or
acknowledged handoff) pose toward the first prediction, then projects that actual
partial target above the floor. It no longer rejects a short approach because an
unexecuted full endpoint needs too much lift. Such partial approaches retain the
committed jaws. The first infeasible target is never skipped. Retargeting remains
bounded to four seconds outside UI and servo loops; the first full target gets
at most 1.8 seconds, retaining time for all five partial approaches. Each arm and
hand-height candidate has a bounded share, checked inside elbow improvement.
Completed prefixes are retained when the budget is reached. Repeated identical
rows reuse their already validated corrected endpoint. `surface_repair.limited_by` records the limiting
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

## Coordinated retargeting and continuation delivery reserve (November 7)

A retained action (row 16, replayed as a held target) needed 62 mm right-hand lift for finger clearance, but the
fixed-height elbow search failed. Joint height/posture search finds a right-hand
lift of approximately 106 mm with the same horizontal target and orientation;
the full 7.5-second stopping route passes the independent checker. The left
hand uses its original approximately 189 mm minimum. This replay uses the
retained model prediction fixture, not an assertion that physical manipulation
has completed. Fixture: tests/Axol.Motion.Tests/coordinated-retarget-request.json.

Desktop observation budgets now include delivery_reserve_seconds, bounded
to 0–3 seconds (missing means the legacy zero reserve). The adapter requests at
least 0.75 seconds, adapting from the measured validation-worker duration.
Actual observation age is no longer inflated by the previous entire desktop
planning duration; F# accounts for its own elapsed planning time. The continuous
planner subtracts the delivery reserve and rechecks the remaining window after
geometry validation, rebuilding and validating a shorter stopped trajectory
when necessary. Retries are bounded. Late arrivals, missed parent handoffs,
expired authority and changed bindings still reject and hold.

The observation lifetime remains 30 seconds with its existing 1-second reserve.
The remote motion authority and all local feedback/tracking/watchdog limits are
unchanged. The received-prediction trace now reports actual receipt-time image
age instead of repeating the age recorded before desktop planning.

The installed Jetson SDK accepted that replay in an isolated process with no motor drivers: 9.68 seconds cold and 0.224–0.225 seconds warm; model construction took 4.57 seconds. These are validation measurements, not movement trials.

Verification: all 463 F# tests passed. The full Python run passed 432 tests with
2 environment-dependent skips; the final deadline-fitting refinement then
passed all 92 motion tests and 30 affected Python timing/continuity/retargeting
tests, including the new long-prediction stopping-window regression. Fantomas,
the benchmark consumer, the Debug build and embedded/deployed source hashes
passed. The matching builds reconnected read-only; a fresh cup-task Preview
showed the corrected elbows-up route alongside the original prediction, with
all three displayed camera tiles live. No physical movement was commanded.


## Full task-path execution clearance reserve (November 7)

Starting at Table ready does not constrain subsequent model targets. A retained
run stopped at a reported left-finger height of 0.5799 m against the 0.5800 m
live minimum. Its post-stop measured joints independently reconstruct to
0.57923 m. The exact moving target at the instant of that stop was not retained;
this evidence does not distinguish tracking deviation from a near-limit target.

`cartesian_table_retarget_v4` retains 5 mm above the live scene height guard over
the complete task path, including smoothing, continuous joins and the stopping
prefix. Retargeted endpoints seek 7 mm (5 mm path reserve plus 2 mm numerical
room). At a 0.570 m tabletop estimate, the live minimum remains 0.580 m, the
planned path minimum is 0.585 m, and corrected targets seek 0.587 m. This is an
internal task planning reserve, not another operator setting or a guarantee
against every tracking error. Table ready and other exact pose targets retain
their existing semantics.

The robot independently checks the whole path and matching version/reserve
metadata. A task start or future handoff below the reserve is rejected before
movement; the current pose must be raised with the explicit Set pose workflow.
The planner may return an independently validated partial approach when a full
Cartesian correction cannot be found inside its existing four-second search
budget. No path may relax the live guard or exceed the approved 200 mm lift cap.
Raw predictions and jaw ordering remain unchanged.

The prior follow-up and coordinated captures begin at a 0.58153 m left-finger
surface: they pass the old nominal floor but intentionally fail the new reserve.
Regression tests preserve those original captures for rejection, and replay the
same predictions from a separately recorded higher start to test acceptance.
A captured post-stop joint discrepancy applied to the new path also passes the
unchanged live guard; larger errors can still stop movement. New failure traces
retain pre-stop measured and commanded joints, per-part heights and feedback
age. The default desktop log records both lowest heights and part names.

The retained replay produced a 12-second stopped partial approach with a
minimum sampled surface height of 0.587238 m; the adaptive between-sample
checker also passed its 0.585 m planning minimum. Desktop planning took 2.82 s.
The installed Jetson SDK independently accepted that same route in a motor-free
process: 4.54 s model construction, 9.67 s cold validation and 0.304–0.305 s for
three warm repeats. These are offline checks, not a completed manipulation trial.

Verification: 472 F# tests passed; the full Python suite ran 440 tests with
438 passing and two environment-dependent skips. The final stop-before-logging
refinement also passed its simulated regression. Fantomas, the benchmark
consumer build, the Debug build and embedded-source checks passed.

Rollout: matching embedded and deployed adapter hashes were verified with
cartesian_table_retarget_v4. The app reconnected read-only with all three
displayed camera tiles live. Ordinary Table ready still places the left elbow
below this scene's global minimum (0.4965 m); Splay elbows was selected for
read-only recovery review. A fresh stereo scan blocked the normal preview near
the left gripper. The existing optional override review generated an 18-second
splayed route with 113 marked intersecting cells and its existing 2 mm travel
margin; no override was approved, hold was not enabled and no movement was
commanded. The recovery therefore remains operator-controlled and has not been
physically commissioned. Splayed destination selection still uses the normal
scene minimum plus 15 mm settling reserve, including when Set pose route checks
are overridden. This does not change the 5 mm task path reserve.


## Clear approaches near the planning reserve (November 7 follow-up)

The subsequent run accepted several roughly two-second stopping prefixes, then
rejected the next route because its right elbow crossed the 0.585 m planning
minimum. The measured holding posture was still clear: left finger 0.585699 m,
right elbow 0.585951 m. This was a route problem, not evidence that Table ready
had failed or that the live 0.580 m guard should be lowered.

Task IK now considers the approach while choosing elbow redundancy. It first
reaches endpoint clearance, then improves the minimum approach clearance while
restoring the same wrist target after each bounded numerical step. A 16-point
screen guides the search; it is not an acceptance check. Every selected branch
also passes the adaptive between-sample surface checker, and the final retimed
trajectory still passes the complete F# and independent robot validation.
Clear raw endpoints also need a clear approach before being left unchanged.

When the initial pose has less than the endpoint's 7 mm reserve, a failed full
target search prioritizes a small Cartesian approach rather than consuming the
remaining budget on distant alternatives. The 200 mm hand-lift bound, horizontal
and orientation tolerances, jaw ordering, four-second search budget, live guard,
and authority deadlines remain unchanged. The operator controls are unchanged. The finer approach protocol is described
below. An infeasible or timed-out search still holds.

The regression fixture `near-reserve-task-request.json` combines the measured
holding posture with an existing retained prediction; it is not the exact lost
request from the last failed run. The earlier planner returned a 3.79-second
boundary prefix for that replay. The revised search produced a 12-second clear
approach, and four successive offline chunks passed. Regression tests include
successive starts, complete path reserve, independent adapter acceptance, and
zero velocity/acceleration at each stopped endpoint. Clearance errors now show
six decimal places and the deficit in millimetres, without incorrectly telling
an operator with a clear starting posture to return to Table ready.


Follow-up validation: 474 F# tests passed; Python ran 441 tests with 439 passing
and two environment-dependent skips. Fantomas, the benchmark consumer and Debug
builds passed. The installed Jetson SDK accepted the new first replay route in
an isolated process without motor drivers (5.29 s model construction, 12.17 s
cold validation, 0.855-0.863 s on three warm repeats). The numerical F# tests run
serially so simultaneous test searches do not consume one another's wall-clock
budgets; production search deadlines are unchanged.


### Exact live prediction and finer approaches

The subsequent read-only Preview reproduced a second case: its raw step 0 put
right_finger_2 at 0.4057 m, 174.3 mm below the 0.580 m live floor. The previous
smallest partial Cartesian approach (6.25%) still required an elbow dip; a
longer 20-second **offline-only** search did not fix it. Production search remains
four seconds.

`cartesian_table_retarget_v5` adds 3.125% and 1.5625% Cartesian approaches. Near
the planning boundary, the search tries 3.125% first, with a bounded share of
the existing search budget. This lets the elbow reposition before a larger
reach. The robot independently verifies the exact allowed fractions, blended
hand pose, lift bounds, held jaws, complete path and stopping derivatives.
Older policy identifiers are rejected; no collision, clearance or tracking
limit is relaxed, and zero-progress/pure-lift fractions remain invalid.

`live-clearance-task-request.json` contains the exact input state and action
values captured from that read-only Preview. Six successive offline chunks,
starting each at the previous planned stop, passed. The first was 11.658 s;
lowest sampled surfaces over the six were 0.585730, 0.586215, 0.585465,
0.585568, 0.586820 and 0.587000 m. Every path also passed adaptive checks
between samples. These are replays of one prediction, not proof of grasp
success or a substitute for testing fresh predictions after physical motion.

For reproducible diagnostics, successful inference keeps a rotating set of
eight numeric-only records in `%LOCALAPPDATA%/Axol.Controller/diagnostics/predictions`.
Each contains the record time (not the camera exposure time), 16 input values
and the original 32 by 16 prediction.
Records are at most 64 KiB, written off the UI thread, and contain no images,
instructions or credentials. I/O failures do not fail inference.


Final verification: 477 F# tests passed; the complete Python suite ran 442
(440 passed, two environment-dependent skips). Fantomas, the benchmark consumer,
Debug build and embedded-adapter source hashes passed. The Jetson independently
accepted the exact fine-approach replay with no motor drivers: 5.21 s model load,
12.14 s cold validation, 0.966 s on three warm repeats.

The matching v5 app and adapter were deployed and source hashes verified. A fresh
read-only task Preview used a different prediction (raw right_finger_2 0.4002 m)
and generated a height-checked corrected route. The Windows preview displayed
that route in blue, retained raw geometry and the table plane, and remained
attached while scrubbing, with all three camera tiles live. Robot-side status
confirmed `readonly`, `enabled: false`, no fault. No motor command or physical
manipulation trial was performed; Start still plans from fresh measurements.


### Handoff-relative approach progress (November 8)

The retained cup run oscillated during partial Cartesian approaches. The repair
was solved from the future acknowledged handoff posture, but the continuous
reference was rebuilt from the older observation posture. Increasing retiming
could place the joining target behind the already committed motion.

`cartesian_table_retarget_v6` binds partial approaches to a `handoff_approach`
reference origin with zero reference offset. The observation timestamps still
bound the unchanged freshness window. Position, velocity and acceleration at
the join still come exactly from the acknowledged parent, and the parent ID,
start time, whole modified path and complete stopping reserve are independently
checked. Full prediction sequences retain their observation timeline and jaw
ordering; they are not restarted at row zero by this change. A mismatched older
retarget policy is rejected.

Near the clearance boundary, the bounded search retains a feasible small
approach while continuing to try larger fractions. It selects the largest
validated fraction found within the existing four-second IK budget. Failure of
another candidate cannot discard the retained valid candidate. Every new
approach starts from the committed handoff (or fresh measured hold), so progress
is carried by that bound posture rather than an unbounded queue or restored
motion intent. Partial approaches hold the committed jaws. Reaching the cup and
issuing its grasp sequence still require suitable fresh predictions.

The adapter computes compact `approach_progress` diagnostics in its isolated
validation worker: horizontal remaining distance before/after, planned advance,
vertical change, chosen fraction and reference origin. Less than 0.5 mm of
planned horizontal advance is marked `limited_progress`; this is diagnostic,
not a completion verdict or new movement authority. `approach_planned`, handoff
parent/time/measured joints and stopped-prefix measured joints appear in the
existing bounded timing trace. No extra FK work is added to each motor tick.

`cup-handoff-predictions.json` retains the eight numeric cup-task captures in
record-time order. The regression replays their raw predictions using simulated
execution of each accepted parent, with earlier observation state and later
handoff state. It checks independent acceptance, horizontal progress, exact
boundary derivatives, unchanged partial-approach jaws, full clearance and
stopping, plus forged origin/offset/parent and obsolete-policy rejection. This
is an open-loop numerical replay, not proof of grasp success: real subsequent
images will differ after the corrected movement. The recorded 500 ms authority
expiry was a separate network stall; its deadline and all local guards are
unchanged.


Verification: 491 F# tests passed. The full Python suite ran 450 tests in
570.7 seconds, with 448 passing and two environment-dependent skips. Fantomas,
the benchmark consumer build, and the normal Debug app build passed. Eight
chronological cup replays passed independent local adapter acceptance; one
measured replay advanced the left hand about 62 mm, with both hands reducing
horizontal target distance on every accepted prefix.

Matching app/adapter builds were deployed through the normal connection flow.
A non-privileged read-only SSH check confirmed installed adapter/pose-asset
hashes. A fresh read-only Windows cup Preview displayed the corrected route,
raw clearance warning and table plane; scrubbing preserved the view and all
three camera tiles remained live. The connection remained read-only, with
wheels disabled and disarmed. No physical motion was started. An additional
privileged on-robot replay/upload of recordings was not performed because
approval review rejected that optional audit; recorded-data acceptance tests
ran locally against the retained SDK 0.2.37 geometry.
# Initial Cartesian commissioning

Cartesian tasks now default to [Observe → Move → Hold](SEQUENTIAL_TASKS.md).
Continuous repeats short stationary-observation cycles; the streaming implementation
described below remains available as an experimental strategy in Setup → Models.


## Successor timing and RTC verification

The [successor experiment](../benchmarks/successor-replay/README.md) records the robot-clock handoff, wrist changes at gripper close, CPU-first GPU fallback and the shadow scheduling comparison. New Cartesian policy servers advertise `cartesian_rtc_version: 2` when they support a committed prefix.
