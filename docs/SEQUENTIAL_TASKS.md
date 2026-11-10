# Observe → Move → Hold

Cartesian tasks now default to `observe_move_hold_v1`. One chunk runs one cycle;
Continuous repeats cycles under the original explicit Start. Setup → Models offers
streaming handoffs as an experimental, session-local alternative. Neither selection
nor Preview grants motion authority. Connecting remains read-only.

Each cycle captures after an acknowledged hold and fresh arm feedback, predicts
once, plans one ordered prefix, uploads it, waits for independent robot acceptance,
executes, holds, and verifies measured response. Inference does not overlap movement
in this strategy. A new camera exposure must be later than the preceding verified
hold. Unused predictions are discarded. There is no scripted cup approach/grasp/place.

The sampled prefix lasts at most four seconds **including its one-second validated
stop**, with at most 10 mm cumulative hand-tip travel per hand. The planner resolves
only as many early Cartesian targets as the short move can use, with a two-second IK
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
entry keeps jaws fixed, cannot use a streaming splice, and retains the four-second
and 10 mm limits. Missing support keeps the prior strict rejection.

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
