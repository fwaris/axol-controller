# Observe → Move → Hold

Cartesian tasks now default to `observe_move_hold_v1`. One chunk runs one cycle;
Continuous repeats cycles under the original explicit Start. Setup → Models offers
experimental streaming handoffs for the workstation planner and saves the selection across restarts. Neither selection
nor Preview grants motion authority. Connecting remains read-only.

Each cycle captures after an acknowledged hold and fresh arm feedback, predicts
once, plans one ordered prefix, uploads it, waits for independent robot acceptance,
executes, holds, and verifies measured response. Inference does not overlap movement
in this strategy. A new camera exposure must be later than the preceding verified
hold. Unused predictions are discarded. There is no scripted cup approach/grasp/place.

The sampled prefix lasts at most eight seconds **including its one-second validated
stop and 1.5-second stationary endpoint tail**, with at most 30 mm cumulative
hand-tip travel per hand. The planner resolves
only as many early Cartesian targets as the short move can use, with a shared ten-second IK
budget and measured-posture warm start. It splits each target into an arm approach
followed by its jaw command. A prefix ending during the approach retains the preceding
jaw state. It does not skip future jaw edges, amplify small predictions, or lower
clearance/speed/collision limits to manufacture progress.

An above-floor measured posture may sit slightly below the additional 5 mm
planning reserve. With negotiated `reserve_entry_version: 1`, a stationary cycle
can take a bounded, model-directed upward approach into that reserve. Every low
gripper/elbow surface must rise from its initial envelope (1 micrometre numerical
allowance); already-clear parts keep the full reserve. Both implementations certify
the interpolated path and require the stopped endpoint to establish the full reserve.
The live scene floor is unchanged throughout. Starts below it still reject. This
entry keeps jaws fixed, cannot use a streaming splice, and retains the eight-second
and 30 mm limits. Missing support keeps the prior strict rejection.

Read-only Cartesian Preview carries the selected strategy through observation and
planning. For Observe → Move → Hold it uses the same measured-posture warm start,
bounded prefix and reserve-entry policy as execution, displays the corrected short
route, and retains all 32 raw targets. Preview emits no executable plan or authority;
Start still captures fresh measured inputs and independently validates its own route.

The Python adapter independently reconstructs the waypoint clock and complete
polynomial including the stop, verifies travel/duration/strategy and observation
bindings, then uses the unchanged local tracking, contact, freshness, joint and
collision checks. Observation age includes inference, planning, transfer, validation
and execution; acceptance and Start recheck the original 30-second expiry. The
configured remote authority budget (500 ms by default) is separate and unchanged.

The desktop and adapter negotiate `sequential_cycle_version: 2` for the eight-second / 30 mm budget, plus `endpoint_hold_version: 2`. Missing or older cycle support rejects Start and plan acceptance. Version 1 is rejected
for task execution so an older desktop cannot silently allocate the shorter tail. The adapter
independently reconstructs the moving prefix and stationary tail, rejecting missing
or altered tail metadata, samples or derivatives. The robot stays in its moving
phase throughout the tail, so the existing 50 ms loop watchdog, 100 ms local
feedback deadline, 2-degree tracking stop, jaw tracking, contact and scene checks
remain active. This does not add time after the eight-second motion budget.

Completion requires at least 0.20 seconds of stable endpoint response within that
tail: each arm joint and each hand’s orientation must be within the configured angular maximum (default 0.60 degrees). Tool translation error must be at most 3 mm and jaw error at most 0.01. An enabled scene guard also
requires the existing 5 mm planning reserve to be established in measured geometry.
Set **Setup > Advanced > Maximum endpoint angular error (degrees)** from 0.10 to 1.00 degrees. The preference saves automatically and applies to the next task; it cannot change a running task. Older files default to 0.60 degrees. App and adapter negotiate `endpoint_tolerance_version: 2` and the effective value; task Start must bind that same value. Mismatches reject. Completion receipts include the effective tolerance. This completion threshold accommodates measured residual joint error; the position, jaw and clearance criteria still apply independently. These completion criteria do not replace or relax the live safety stops. The position threshold is 3 mm: the recorded 2026-11-12 cup cycle reached 2.009 mm with joint, orientation, jaw and clearance criteria already satisfied. This threshold changes completion evidence only; planned targets, scene clearance, the live two-degree tracking stop and the eight-second deadline are unchanged. Failure
retains hold and ends the task; it cannot recapture, extend movement or rearm.
Successful completion retains the validated joint and jaw endpoint as the hold
target, rather than replacing it with lagged measurements. Only then may Continuous
capture the next observation. Completion receipts include endpoint errors and
stable settling time. The stationary tail now reserves 1.5 seconds inside the same
eight-second cap, leaving at most 6.5 seconds for the validated moving/stopping
prefix. This can shorten the accepted prefix; it does not increase speed or extend
the deadline. Settling evidence uses distinct robot feedback timestamps captured
after the stationary boundary; repeated loop reads or feedback gaps cannot count
as stable time. Failure receipts include current/longest stable time and the last
out-of-tolerance measurement, even when the final sample is within tolerance.
A persistent offset beyond a completion limit still stops the task.

## Receipts and evidence

The UI distinguishes Observing, Predicting, Planning, Awaiting robot acceptance,
Moving, Verifying, Holding and a specific rejection. An upload acknowledgement is
not execution. Cycle identity equals the robot-issued observation ID; accepted,
started, verifying and completed receipts additionally bind the robot's plan ID.
Late replies cannot grant authority after Freeze, cancellation or a different run.

`D:\s\diagnostics\axol-cycles` contains flat GUID cycle folders, capped at 100
cycles or 500 MiB, outside Git and OneDrive. Inputs include the exact prepared PNG,
measured observation and prompt, exact serving parameters/contract, raw prediction,
resolved and corrected waypoints, complete submitted trajectory, upload receipt,
acceptance/validation timings, execution receipts, bounded measured samples and final
outcome. A robot acceptance receipt maps the submitted trajectory to its execution
plan ID. Rejections contain the stage and reason. Only owned GUID folders are pruned.
The exact robot-issued planning request is saved before planning, including on
rejection, so a failed cycle can be reproduced without reconstructing scene settings.
File work runs off the UI/heartbeat paths. Recording errors are visible in Details.

Three consecutive rejected planning/acceptance cycles stop the task. Three completed
cycles with meaningful commands but less than 20% response hold with “Robot did not
follow the target”; three negligible predictions report “No feasible movement”.
Signed translation (1 mm scale), orientation (0.5° scale) and jaws (0.01 scale) all
contribute, so orientation-only and jaw-only actions can count as measured response.
Three alternating cycles with less than 25% net response relative to their total
response report “Repeated reversing predictions”. These are diagnostic stops, not
task-completion classifiers. Freeze and faults still require explicit reactivation.

## Model contract audit

The existing training and serving contract remains unchanged:

- Camera order: head left, head right, left wrist, right wrist; native 960×600
  views form the 1920×1200 mosaic. Bicubic antialiased resize produces 307×192 RGB,
  followed by 13 right-side reflection columns to 320×192. F# preprocessing is
  checked against pinned PyTorch images (maximum one RGB level rounding difference).
- Input tool poses derive from measured observation joints, never future labels.
  Training FK uses the archived recording geometry; live binding independently uses
  the SDK 0.2.37 geometry. The explicitly supported geometry mapping is preserved.
- The fixed per-hand anchor is the measured tool transform at exposure. All 32
  target transforms are relative to that same anchor, not the previous target.
  Joint inputs are radians; translations are metres; 6D rotation encodes columns
  one and two; left ten channels precede right ten; jaws are 0 closed / 1 open.
- Recorded 60 Hz targets are sampled at stride four (15 Hz), beginning at the
  observation frame. Training normalization comes from the training split only;
  the vLLM adapter applies that contract once on input and inverts it on output.
  Native joints remain runtime controller inputs, not Cartesian action outputs.
- Serving retains 16 denoising steps, guidance 1.5, flow shift 5, seed 42 and the
  training prompt layout. The exact resolved serving prompt is recorded separately
  from the preprocessing prompt so representation replacement is auditable.

## Commissioning

First verify fresh Preview with matching app/adapter versions. Then the operator
starts one supervised cycle and examines accepted/start/completed receipts and
commanded versus measured response. Next run ten supervised sequential cycles.
Actual success is an operator-confirmed grasp, transfer and release of the cup stack;
arm movement alone is insufficient. Target three successful transfers in five trials
before enabling streaming or increasing speed. If predictions remain ineffective,
stop and review recordings before deciding about retraining or another controller.

Offline simulation verifies controller execution, not cup manipulation. Numeric
cup replays lack synchronized images and cannot establish checkpoint perception or
task success. Retained predictions are not successful demonstration labels.

## Verification, 9 November 2026

- All 542 F# tests passed, including fixed-size layouts and stable observation
  parents. The benchmark consumer built without warnings and Fantomas passed.
- The full robot Python suite ran 503 tests with two environment-dependent skips.
  After the final receipt-ordering change, all 11 sequential tests passed, including
  evidence retention and authority revocation on the third rejected/no-op cycle.
  The seven serving tests and 20 training/data contract tests also passed.
- Sixteen recorded measured inputs matched the F# tool-state computation within
  `2.96e-8` (float32/float64 rounding). Existing image parity fixtures cover camera
  order, colour and preprocessing.
- Eight retained cup predictions passed F# geometry checks and independent Python
  trajectory/clearance/dynamics acceptance at the current 0.570 m tabletop setting
  (0.580 m minimum). Each prefix lasts four seconds; hand travel ranges from
  0.056 to 3.96 mm and planning took 2.60–3.40 seconds. These weak predictions
  have not been amplified. The native SDK collision driver is unavailable in
  this offline audit; it remains enabled on the real adapter.
- Recorded actions from episodes 356/frame 380 and 360/frame 148 passed FK,
  F# planning, independent acceptance and simulated execution, with matching
  commanded/measured response. Episode 245/frame 628 was rejected because its
  conservative open-gripper envelopes intersect; that check was retained.
- Matching builds were deployed with verified hashes and connected read-only.
  A fresh cup Preview resolved 32/32 targets and passed full joint-trajectory
  validation with all cameras live. No physical task execution was initiated
  during these checks. The one-cycle/ten-cycle and cup-transfer commissioning
  milestones remain operator-supervised work.

Reproduction artifacts are in the checkout's ignored `temp/sequential-replay`,
`temp/sequential-demonstrations.json`, and `temp/sequential-contract-audit.json`;
they are offline evidence, separate from the bounded live-cycle recording directory.

### Above-floor reserve entry follow-up

The 18:36–18:37 cup attempts were rejected before execution: the lowest left
finger surface was 0.58427–0.58453 m, above the 0.580 m live limit but below
the extra 0.585 m planning floor. The negotiated short entry now plans an
approach to the first model target with bounded upward correction and fixed jaws.
Both reproduced entries end at 0.58700 m without dipping below their initial
surface height. Two other recent captures retain the ordinary full-reserve path.

All four numeric replays pass F# geometry and independent Python acceptance,
including the complete stop. They last four seconds with 2.89–8.07 mm cumulative
travel per hand; desktop planning took 0.23–0.76 seconds on this PC. The native SDK
collision driver remains a live-adapter check, unavailable in the offline audit.
Artifacts: `temp/reserve-entry-replay/{summary,independent-audit,heights}.json`.
The clean full F# run passed 547 tests, including new support-mismatch, low-start,
incomplete-entry, cancellation and between-sample-dip cases; Fantomas and the
benchmark consumer build passed. These are planning results, not a physical
cup-transfer result.
The final full Python adapter suite ran 510 tests with two environment-dependent skips
and no failures.

The matching final app and adapter reconnected read-only with verified deployment
hashes. Two fresh live cup Previews passed the sequential planner from the current
measured posture, resolving the first useful target and showing the corrected route.
The three displayed H.265 views remained live and local preview playback was checked.
No robot movement was initiated during this verification. A supervised execution
receipt and measured response are still required to establish physical progress.

### November 9 supervised-start follow-up

The 20:17 attempt initialized the grippers but stopped at task start before
observation or inference: the modeled left finger was 0.5795 m against the
configured 0.5800 m minimum. Subsequent starts reported 0.5794–0.5795 m. The later
measured capture resolved to 0.5792 m. These are model coordinates; they do not
prove physical contact. The earlier above-floor reserve-entry fix deliberately
does not authorize a task starting below the live floor.

The Set pose audit also identified a route-selection problem: the explicit scene
override discarded height guidance and selected a long, dipping route. Splayed
Table ready now prefers the existing validated lift-first route while retaining
the explicit override contract and exact destination. See DEFAULT_POSES.md.
The full F# suite passed 549 tests; the Python suite ran 511 tests with two
environment-dependent skips and no failures. Formatting and the benchmark build passed.
Physical repositioning and a successful short task execution remain unverified.

The updated normal Debug launch copy reconnected read-only. Deployment verified
all 43 adapter files unchanged; this follow-up changes desktop route preference,
not the robot runtime. Fresh splayed Table-ready Preview with the existing scene
override passed in about eight seconds and reported a 0.600 m lowest target
surface. Local playback reached the destination with all three displayed camera
views live; the arm session remained ReadOnlyArms. The operator was asked to
perform the supervised Move before another task cycle.

### November 10 short-cycle progress repair

The retained cup runs executed accepted four-second plans, but repeatedly sampled
the opening of a roughly 30-second quintic posture transition. One completed
cycle commanded only 0.16 / 0.52 mm of left/right hand displacement while its raw
first targets were 48 / 89 mm away. Replanning from rest restarted the slow
opening phase, preventing the ordered approach from reaching its jaw command.

Short-cycle retargeting now first searches the existing audited partial approaches
for a nearby destination: at most 9 mm hand displacement and 0.07 rad per joint.
It holds jaws during that approach and keeps the original fixed-anchor targets.
IK prefers a nearby redundant solution before an unrestricted branch. The short
prefix clock is then searched directly, with all existing reserved speed,
acceleration, tip-speed, ten-millimetre cumulative travel, geometry and complete
stopping checks. Streamed handoff timing is unchanged.

Eight recent captures replay successfully through F# and independent Python
acceptance. The formerly submillimetre example produces approximately 4.2 / 5.8 mm
of hand travel within four seconds. Its installed SDK collision validation also
passes in a separate camera/motor-free robot process. These are route acceptance
results; measured execution and cup transfer still require operator commissioning.
Artifacts are in the ignored `temp/current-progress-replay` directory.

The progress monitor no longer credits feedback jitter as progress after three
negligible planned commands. Orientation-only and jaw-only meaningful commands
remain eligible. Authority expiry still requires explicit reactivation; the
configured remote budget and local guards are unchanged.

Rollout verification passed 551 F# tests and 517 Python tests (two environment
skips), plus formatting and the benchmark consumer build. A fresh-process
sequential integration run passed all twelve cases. The normal Debug app was
rebuilt and reconnected with the matching adapter; arm telemetry remained
ReadOnlyArms at epoch 1, base enable/arm were false, and fresh live cup Preview
passed full joint trajectory validation. All three camera tiles remained live.
No physical movement was initiated by these checks. Supervised cycle receipts
and an operator-confirmed cup transfer remain the commissioning criteria.

### One-chunk terminal receipt ordering

The first authorized physical short cycle reached Moving and then Holding with
no tracking fault, but an already-in-flight task heartbeat arrived after the
one-chunk run had been revoked on successful completion. That heartbeat produced
a false failure which overtook the queued completed receipt. The desktop then
stopped the run before retaining its measured outcome.

The adapter now retains a bounded history of successfully completed run/session
identities. Their late task pulses are terminal no-ops so completion receipts can
drain in order. They cannot renew movement authority, cancel a newer run or
change its epoch. Unknown and fault-revoked run pulses retain the existing failure
behavior. Regression tests exercise the actual command dispatch path, including
late pulses after completion and while a different run is active.

Sequential task failures retain the same bounded timing/authority trace as streamed
tasks. In particular, an expired heartbeat reports its UI sample age and robot
receive gap, allowing input starvation to be distinguished from delayed delivery.
This changes diagnostic evidence only; authority deadlines and stop behavior are
unchanged.

### Authorized physical-cycle evidence

After the completion fix, one live One-chunk cycle produced all five execution
receipts and ended in Holding. Commanded left/right hand displacement was
1.47 / 2.84 mm; measured displacement was 1.42 / 2.04 mm. A subsequent Continuous
series completed twelve cycles, with approximately 10 / 27 mm net measured hand
displacement. It was stopped deliberately for inspection. Another series completed
five cycles before the configured 500 ms authority deadline stopped it. There
were no joint-tracking or scene-clearance failures in these eighteen verified
moves. The cup stack had not been transferred; hand motion alone does not establish
task completion.

Evidence is retained in the bounded local cycle store. The twelve-cycle run is
`2ffd49fe-090f-48e7-b1a5-1cf333e572b9`; the subsequent five-cycle run is
`cb148066-e68e-46a7-a159-e71bf4d394f8`. Offline summaries are in the ignored
`temp/authorized-progress-*.json` files. A separate post-trial sample of 300
read-only ICMP probes measured 81 ms median, 94 ms p95 and 208 ms maximum. These
are network round trips, not WebRTC authority delivery measurements.

With the richer failure diagnostics deployed, a further series completed two
moves before another authority stop. The decisive robot trace reported fresh
desktop input (7.8 ms old), a 460.6 ms gap between received authority packets,
and a lease 59.4 ms overdue. This identifies delayed delivery rather than stale
UI input for that event. The active WebRTC session also had robot-to-SFU ICE/TCP
connections; an SSH transport comparison is required before attributing the gap
to TCP specifically. The 500 ms budget was preserved. Twenty short physical
cycles now have verified completed receipts, but the cup transfer is unconfirmed.

One read-only reconnect also produced a dark head-left sensor image (native
mean 22/255) while head-right remained around 118/255. A clean camera reopen
restored the image without exposure changes. This is an intermittent native
camera startup issue, separate from the encoded transport and completion fix.

### SSH comparison and endpoint drift

The operator-approved SSH comparison retained the same 500 ms authority budget,
model, scene height and motion limits. Run
`2189d920-c9fb-4af7-b40f-1d39b576a8c9` completed ten cycles and reached its
120-second task limit without an authority expiry. Its net measured hand
displacement was approximately 16 mm left and 16 mm right. Two command replies
took over 500 ms, but the independent authority path stayed valid. This short
trial supports investigating the LiveKit delivery path; it does not prove that
TCP is the only cause or establish a network latency percentile.

A repeat Start was blocked before movement by the existing scene-floor guard.
The retained last completed pose puts `left_finger_1` at 0.579890 m against the
0.580000 m minimum. The planned endpoint was 0.586984 m, while the left elbow
was still 0.99 degrees short of its target. Across the ten cycles, measured
finger height fell from 0.588015 m to 0.579890 m despite endpoints near 0.587 m.
At that time the executor changed its hold target to measured joints at each cycle
boundary. This can retain the uncompleted tracking error and explains a possible
accumulating loss of clearance. The next controller change should verify endpoint
settling while retaining its validated target, within the existing bounded move
and authority contract; it must not lower the floor or relax tracking limits.
No recovery or clearance override was commanded during this comparison.

The audit is retained in ignored `temp/ssh-surface-floor-audit.json`, with movement
and target-drift summaries in `temp/authorized-progress-2189d920.json`. The cup
stack was not transferred. The original WebRTC selection is restored read-only
after this temporary comparison.

### Bounded endpoint hold correction

The replacement planner reserves the stationary endpoint tail inside the same
four-second route. A lagging-servo regression completes three consecutive cycles
without replacing the endpoint hold target. A stuck-servo case fails at the bound;
no next prediction or extra settling movement is authorized. Tail tampering and
old-client capability mismatches reject. Local freshness, watchdog, tracking and
500 ms independent authority failures still stop during the tail.

All eight retained cup predictions pass the updated desktop planner and independent
Python replay, with 0.59–5.82 mm cumulative hand travel per hand. A separate read-only
Jetson process also accepts the complete route using installed SDK collision
validation. In 1,000 warmed calls, the new endpoint-response calculation measures
2.53 ms median, 3.03 ms p95 and 3.61 ms maximum on the Jetson. This is the added
completion calculation, not the entire control-loop cost or a relaxed watchdog.
Artifacts are in ignored `temp/endpoint-*` logs. Physical settling and the cup
transfer remain separate commissioning results.

Rollout checks passed 554 F# tests in both Debug and Release, plus the full 528-case
Python run (two environment skips), Fantomas and the benchmark consumer build.
The normal Debug app deployed matching adapter hashes and reconnected read-only.
Fresh cup Preview then rejected the existing measured start: `left_finger_1`
at 0.5742 m against the unchanged 0.5800 m minimum. Both ordinary and splayed
Table-ready recovery previews also reported depth returns near the left gripper
(cells `(8, 22, 22)` and `(8, 24, 22)`). No task or pose trajectory was executed
in this rollout. Physical endpoint settling and further cup cycles remain blocked
until a safe recovery/scene correction passes the existing checks; no height,
depth override, deadline or tracking relaxation was used.

The subsequent recovery audit captured measured `left_finger_1` height 0.573580 m.
A left-only, orientation-preserving 11.7 mm upward candidate ends at 0.585280 m in
3.1667 seconds including a 0.75-second stationary tail; the right arm is unchanged.
It passes F# recovery/body checks and an independent, motor-free process on Axol
using the installed SDK, Python recovery, cross-arm, velocity, acceleration and tip
speed checks. This remains a rejected diagnostic candidate: both depth checkers
find `left_gripper` overlap at cell `(8, 23, 23)` at sample zero. The captured scene
therefore prevents every route with that same start from passing the unchanged
depth guard. The candidate was neither submitted for execution nor called safe.
Local artifacts: ignored `temp/left-recovery-candidates.json`,
`temp/left-recovery-independent-audit.log` and
`temp/current-left-recovery-observation.json`. Physical inspection/repositioning and
a new depth observation are required before another guarded attempt.

### Depth self-return and geometry audit (2026-11-10)

The initial recovery conflict `(8, 23, 23)` came from two pixels on the visible
front table edge at approximately 0.541 m, not from the gripper. The legacy depth
box extended to 0.513 m although the lowest SDK finger hull was 0.574 m. The F#
and independent Python depth validators now bound each SDK gripper body and each
finger separately, transformed into the robot frame. Finger hulls still cover
both ends of jaw travel. Arm boxes, the 10 mm depth margin, interpolation padding,
scene height minimum, tracking and authority checks are unchanged. The forward
approach diagnostic uses these same part envelopes.

This fix does **not** remove self returns or occupied cells. Regressions retain
collisions at body/finger vertices and both jaw extremes, and reject missing SDK
surface geometry. The original table-edge-only fixture passes both validators.
The complete retained observation still rejects the 11.7 mm / 3.1667 s recovery
at `left_w1`, cell `(8, 26, 25)`, sample zero. Its pixels include the robot's own
left gripper near the table edge. A 40 mm cell can mix self and environment
returns; deleting that whole cell or masking the whole projected jaw envelope
would also discard possible obstacles.

Four existing exposure-bound captures were compared to rigid gripper hulls. For
the left body the signed median depth residual varies from 13.4 to 28.6 mm;
this includes occlusions, background and collision/visible-mesh differences and
is **not** a calibrated camera-error estimate. It does not establish the accuracy
needed for automatic self filtering within a 10 mm clearance. No camera transform
was fitted to make the current path pass. Safe point-level self classification
needs validated camera/visible-geometry correspondence and measured jaw geometry;
ambiguous and occluded returns must remain obstacles/unknown.

Local diagnostic artifacts (ignored, no motion authority):
`temp/self-depth-projection.png`, `temp/self-depth-remaining.png`,
`temp/self-depth-history-alignment.json`, and
`temp/refined-left-recovery-candidates.log`.

The matching builds were loaded and the deployed Python depth source hash was
verified. Fresh read-only Preview (`8ba4ff4e-a63d-4c2c-af7d-aac9d2267389`) still
rejects `left_w1` at `(8, 26, 25)`. Measured left finger minimum was 0.573737 m.
A fresh 11.7 mm upward candidate ends at 0.585437 m in 3.1667 s including settling;
F#, Python and installed SDK mechanics pass, while both depth validators reject
sample zero. No pose move, recovery or cup-task cycle was executed. The session
remained ReadOnlyArms (epoch 1), with live cameras and no armed base.

Validation: 557 Release F# tests passed; 529 Python cases were run, with 528
passing and one obsolete coarse-box obstacle fixture failing. That fixture was
replaced by a real finger-sweep obstacle `(9, 24, 16)` and its focused integration
rerun passed, including F# detour planning and independent Python validation.
The real OpenCV stereo tests ran (no environment skips). Fantomas, the benchmark
consumer build, Debug app build and `git diff --check` passed. Source changes
were confined to depth envelopes and corresponding regression/documentation work;
no occupancy filtering, motor-loop, authority, height or speed policy was changed.
### Pixel audit of the existing stereo observations

The detailed SDK visual bodies have 3,710 triangles per gripper; the 68-triangle collision proxies are unsuitable as optical surfaces. The recorded fixed camera mount was evaluated without fitting it to the blocked trajectory. Four distinct measured poses from camera 59646110 have three rectified intrinsic calibrations. In the held-out cup-scene capture, **none of 1,463** eligible left-body interior pixels had valid stereo depth. The other held-out left body had 79 measurements and a 14.0 mm p95 absolute depth residual. The two right-hand held-out p95 values were 20.9 and 44.2 mm. Outline agreement also failed. These are image/mesh discrepancies, not a measured camera displacement, and cannot justify discarding the blocking voxel. The shipped alignment report is rejected; the live filter retains all depth pixels. The next useful calibration is several poses within one camera session, in clear space, with texture or known rigid landmarks visible in both eyes.

Live retry: Set pose Preview captured `a2d5800a-ac90-476f-9899-12014f47cbbc` with the updated adapter. The archived mask removed zero pixels and the resulting occupancy was identical to the raw grid. All **337** source pixels for blocking cell `(8, 26, 25)` were outside the rendered rigid robot projection; none could be identified as the left gripper. They lie next to the gripper and the visible table edge. This does not establish physical contact. The measured left finger minimum was 0.573688 m. A left-only 11.7 mm upward path reached 0.585388 m in 3.1667 s including settling. Desktop physics and independent installed SDK checks passed, but both depth validators rejected the start at `left_w1`. No recovery or cup-task movement was issued. See `temp/pixel-self-live-block.png` and `temp/pixel-self-jetson-recovery.log` for the image and independent result.

### SDK initialization handoff

Task gripper initialization can replace the pose-only SDK instance. That handoff
waits for the current hold command to finish before disconnecting the old core,
and keeps command delivery suspended until the replacement reports its measured
hold target. Queued commands recheck the initialization phase and their session
and epoch before delivery. Stop while waiting discards the pending initialization;
a command failure stays latched and cannot be cleared by enabling again.

Bounded task diagnostics include `sdk_enable_started`, `sdk_enable_completed`,
`sdk_enable_failed` and `sdk_command_failed`, with operation, phase/epoch, duration
and the SDK failure reason where applicable. These events do not grant authority.


### IK progress selection and authority cleanup

Cartesian resolution and clearance retargeting share a 10-second numerical search
allowance in task execution and read-only Preview. Time already spent resolving
tool poses is deducted before clearance IK. The original observation lifetime,
network delivery reserve, independent validation, eight-second move/stop/settling
budget and one-second configured remote authority timeout remain separate.

Stopped cycles search nearby joint solutions first, inside a 0.30 rad
candidate radius and 29 mm endpoint allowance (reserve-entry recovery retains 0.07 rad / 9 mm). Candidates retain the model's first
tool target and jaw ordering. The search may use up to the existing one-degree
repair orientation allowance, and ranks feasible alternatives by tool progress
before joint rearrangement. Nearby null-space seeds explore alternative elbow
configurations; a soft preference retains up to 5 mm of additional elbow room
without adding a new clearance requirement. Exact orientation and minimal lift
are preferred whenever feasible. It does not amplify predictions or skip targets. The
complete retimed path still passes dynamics, cumulative 30 mm hand travel,
clearance reserve, self-collision and independent SDK validation.

Task failure or timeout clears the desktop operator token, intent and pending pose
requests when it sends Stop. Adapter capabilities and initialized gripper resources
remain available. Late acknowledgements cannot restore authority. A new read-only
Preview receives failures under its new request identity instead of remaining in
Preparing. Moving receipts carry planned hand distances; completion receipts carry
measured outcomes. The UI labels planned distances explicitly.


### Larger bounded progress, 12 November 2026

Cycle budget version 2 permits up to eight seconds including the unchanged
one-second braking reference and 1.5-second stationary tail, and 30 mm cumulative
hand-tip travel per hand. These are ceilings, not forced motion or increased speed.
The user-approved 0.30-radian nearby IK candidate box and bounded null-space seeds
allow more elbow alternatives; all native joint limits remain unchanged. Endpoint
candidates are capped at 29 mm, then the complete retimed trajectory independently
passes the 30 mm cumulative bound, existing speed/acceleration/tip-speed limits,
clearance reserve, collisions, endpoint settling and observation lifetime checks.
Within one hand target, smaller joint rearrangements are preferred over gratuitous
extra elbow headroom; all required elbow clearance remains a hard constraint.

The first model target remains the goal and approach fractions stay paired for both
arms. Jaws stay held during a partial approach; no later grasp/release is skipped.
Old adapters/desktops cannot negotiate this budget. Start remains explicit; the
configured one-second remote authority deadline and robot-local checks are unchanged.

### Larger-prefix replay results

All 18 retained cup requests produced eight-second stopped plans and passed the
installed Jetson SDK collision validator read-only. Planned tool-centre travel
ranged from 2.47 to 9.54 mm; cumulative tip travel stayed below 10.09 mm in these
particular predictions, despite the new 30 mm ceiling. The latest five requests
planned about 1.7 times the previous left-hand travel and 2.0 times the right-hand
travel. These are replay comparisons, not measurements of new physical execution
or proof of cup transfer. Some targets remain limited by feasible elbow clearance.

### Remote timeout follow-up, 12 November 2026

Two physical eight-second cycles reported measured hand translations of 7.47 /
14.03 mm and 6.48 / 18.45 mm before the next cycle lost remote authority. The
recorded arrival gap was 1,070.65 ms against the then-selected 1,000 ms budget.
The operator approved a shared 2,000 ms Arms/Wheels budget, now selectable and
persisted offline; 500 ms remains the legacy default. Both session startup
commands were verified at 2,000 ms after read-only reconnect; this verifies
configuration, not a successful arm handshake. The recorded gap
passes a deterministic authority replay at 2,000 ms; expired leases still cannot
be revived. Local feedback/watchdog/tracking, observation lifetime, collision
validation and eight-second / 30 mm trajectory limits are unchanged. Increased
remote tolerance permits a longer interval before stopping after link loss.
Actual cup transfer remains unconfirmed.

The rollout reconnected the base and live cameras without movement. The arm
claim was independently refused by the SDK: right `WRIST_3` read +166.4 degrees
in the motor frame, inside its far-stop/single-turn-wrap ambiguity band. No
arm telemetry or authority handshake was established, so no physical task
trial was performed with the new budget. This encoder ambiguity requires
manufacturer-guided recovery at the robot; timeout changes do not resolve it.
The SDK check was retained.


### Confirmed stationary wrist reference recovery

The operator subsequently confirmed that the update changed software/hub firmware
only, without motor replacement or re-zeroing. The retained valid observation and
fresh readings of all four wrists agreed within 0.12 degrees. The narrowly scoped
same-boot reference described in `ARM_CONTROLLER.md` restored the real arm channel
read-only: right WRIST_3 reported 76.364 degrees, no fault, with no motor/encoder
writes. The installed SDK resolver and all native motion checks were retained.

A fresh ordinary and splayed Table-ready Preview then reached collision checking
but rejected a depth return near `left_e1`, voxel `(6,25,25)`. Camera alignment was
not qualified, so self-filtering retained all returns. This is a separate scene
problem; neither Preview authorized movement or enabled the scene override. No
physical pose move or new cup-task cycle was performed in that verification.
