# Arms / Wheels controls

The Cartesian model supports **One chunk** and **Continuous** with the matching
`continuous_v1` server and adapter. Preview remains read-only; Start captures fresh
inputs and grants the existing explicit task authority. Continuous predicts and
stitches validated joint routes until Stop/Freeze, completion when enabled, or the
time limit. An unavailable/late successor produces a validated hold. Existing
scene clearance, collision, tracking, freshness and authority checks still apply.
Older Cartesian single-chunk servers continue to disable Continuous Start.

Connect starts read-only. Choose **Arms** or **Wheels**, or use an explicit
**Move / Start** action. There are no workspace, envelope-clearance or completed
playback checkboxes in the operator workflow.

## Arms

**Setup → Cosmos models** groups the motion policy, optional completion verifier,
and arm chat/navigation settings. Motion policy selection saves automatically.
**Save chat settings** applies the chat URL and model.

Under **Policy-serving backend**, select a saved endpoint to switch immediately.
The robot stays connected. The selector and its editor lock while a task is running.
Use **Add** or **Edit** to enter a name and loopback HTTP base URL, then **Save and select**.
**Remove** selects the first remaining backend. The list and selection survive restarts.
Switching discards the previous model preview and checks the selected endpoint automatically.

The built-in **Blaze** entry uses
`http://127.0.0.1:18111`. Blaze defaults to preview. For supervised one-chunk
testing, launch the server with `--execution single_chunk_v1` and seeded noise.
Use `--execution continuous_v1` for a server supporting both task modes.
The Jetson Cosmos task workflow requires **Continuous** and a measured table height.
Inspect the model status before starting. Start captures a fresh
observation. In both backend modes the workstation solves the targets and checks the trajectory before upload. Axol independently validates the uploaded joint trajectory before execution.
The motion model uses 16 inference steps, guidance 1.5, flow shift 5 and seed 42.
[Blaze build and launch instructions](https://github.com/fwaris/rust-cosmos#build-and-serve)

Enter a task and choose **One chunk** or **Continuous**. Preview is optional and
enables no motors. **Start** prepares current-pose arm hold, checks the required
local model services, captures fresh observations, validates the trajectory,
and executes the requested operation. One chunk executes once and holds without
requesting another prediction. If the full prediction cannot fit the motion
window, it executes a short validated prefix instead. Continuous holds after
each move, captures fresh observations, and predicts again until its configured
time limit, Stop, or Freeze. Automatic goal detection is off by default. The execution choice is retained;
existing task cards keep their own choices. One chunk is the initial default.

Cold gripper initialization is explicit in **Initialize grippers & Start**;
calibration can open the jaws. Switching modes or setting a pose never initializes
grippers. Initialized SDK resources remain available across mode switches.

**Set pose** has Preview and Move buttons for **Table ready** and **VR ready**,
plus **Splay elbows** and a shared **Override table/depth checks** checkbox.
Splay keeps approximately the same wrists while raising the elbows. A valid scene
height selects a calibration above the scene margin plus 15 mm settling reserve,
including when Override is selected. Override changes route validation, not this
height-selected endpoint. With the height setting Off, Splay uses its stored preset.
Preview is optional. Move plans afresh and automatically parks and prepares arm
hold without initializing grippers.

The override skips estimated table footprint, scene-height and depth obstacles
for these pose moves only. Task settings remain unchanged. No separate recovery,
scene review or approval step is required. The checkbox clears on disconnect;
changing it discards the previous preview. Joint/self-collision checks, motion
limits, contact, tracking, freshness, authority stops and Freeze remain active.
See [scene override protocol](ARM_CONTROLLER.md#simple-set-pose-scene-override).

Selection alone commands nothing. Before starting a returned pose plan, the adapter waits up to 100 ms for a sensor packet captured after planning and rechecks the session, authority, posture and environment. The execution watchdog starts when movement is committed. An immediate stop clears Planning and displays its reason even when the UI never sampled a Moving state. Local feedback must still be no older than 100 ms. When a pose fails, Copy diagnostics includes the feedback ages around a refresh attempt and the exact age at rejection. Both destinations and minimum-forward-clearance
planning are unchanged. Advanced saved/joint/hand plans use the same selected
environment model and a separate explicit Move action.

Table ready retractions over 10 mm lift each retracting arm before transferring them toward the selected
pose, then settle at its exact calibrated joint target. The lift may use sideways
space but holds hand forward/backward position within 1 mm until the retracting hands have
risen at least 19 mm. It protects gripper, elbow and forearm envelopes during the
lift and prevents a later undershoot below the lower of their starting and final
heights. Complete retimed paths and interpolation still pass the existing
mechanical, enabled scene, speed and stopping checks. The same motion order applies
with the scene override selected; the override does not disable contact or tracking
protection. No direct joint-transition fallback is used when lift-first planning
fails. Preview shows the actual lift, transfer and settle route; Move remains the
explicit motion action. Depending on the measured posture, this deliberately slow
route can take more than a minute.

**Set pose → Adjust table height** shows Jelly's measured percentage of calibrated column travel. Park away from the table edge with an unobstructed vertical sweep. **Park & hold for lift** holds the present arm and gripper posture and parks the wheels. Release Page Up before the first raise, then hold it to raise at the robot's configured lift speed. Releasing it stops the column. Each press ends after at most three seconds or a reported rise of two percentage points, subject to feedback and stopping distance. This allows the vendor's two-second startup window. The panel shows the current bound. After the bounded stop the desktop reports the starting and stopped heights. If no rise registers, it also reports whether the board acknowledged jogging. A new raise needs a new preparation. Focus loss, Freeze, expired input, stale feedback or a fault revoke lift control. Driving, arm routes and tasks cannot use lift authority.

Copy diagnostics includes the last lift attempt. The desktop also keeps a rotating `%LOCALAPPDATA%\Axol.Controller\lift-history.jsonl` with the stop reason, requested duration, measured heights, jog and movement flags, and peak board velocity. After measured standstill the app requests fresh stereo depth. It reports the lowest finger height on each side in the robot frame and checks observed cells over the first 100 mm of straight forward approach with a 50 mm vertical allowance. Returns can include the robot. Gaps and occluded surfaces remain unknown. The result is an inspection aid and never arms the wheels. New lift heights invalidate earlier measured footprints and pose reviews. Measure the table again in the new lift frame before using a measured footprint or gripper height setting.

**Set pose → Table settings** opens the two independent checks. **Measured** uses the
table height and four edges saved in the current parked robot frame. After moving
the base or reconnecting, verify and save the table in the new frame. The
**Scene height clearance** setting applies the height plus 10 mm
everywhere, including beside the table. On this model the exact VR ready pose
puts the lowest finger at 0.0031 m in robot coordinates. A global minimum of
0.461 m excludes that destination. For a table beside the hands, the footprint
models where the obstacle actually is. With both settings Off, Preview still
checks robot geometry but cannot establish clearance to the table.

## Wheels

Selecting Wheels stops existing tasks and arm transitions, waits for arm-stop
and base-parking acknowledgements, holds the current posture, prepares wheels,
and activates driving only after neutral input. No carry posture or reconnect
is required. Hold Shift + W/S for forward/back, A/D for sideways, Q/E for turn.
Demand is capped at 0.05. Normal key release stops motion while keeping Wheels
ready. Space, Freeze, focus loss, expired input, or a fault stops/disarms; select
Wheels again to reactivate. **Stop & park** returns to Arms after parking is
acknowledged. Cosmos base navigation and the Position robot wizard are absent
from the operator interface.

## Setup and table model

Motion uses [direct vLLM serving](POLICY_SERVING.md) at `http://127.0.0.1:8009`;
the former gateway endpoint migrates automatically.

Settings contains the connection, table geometry and model endpoints. Use
**Setup → Cosmos models** for motion policy, arm chat and completion endpoints. Required model health is
checked automatically at Start. One chunk checks only its motion service;
Continuous also needs only the action model by default. To enable automatic goal
detection, choose **Tasks → Continuous → Continuous completion → Automatic
goal detection** and configure the completion service in **Setup → Cosmos models**. That opt-in checks both
services and enables completion verification; the default **Stop / time limit**
never calls it. Retry and a fresh Start recheck previously unavailable models.
Failures remain visible with Retry and selectable/copyable diagnostics.

[Historical warm policy serving latency](POLICY_LATENCY.md) measured approximately
1.3 s reported inference and 1.5 s through the retired gateway on the RTX 5090 Laptop GPU.
These timings exclude camera capture, robot-network transfer and route validation.

**Table model: Off / Measured** covers tasks, preset routes, and advanced arm
plans. Off is the default and needs no manual table dimensions; the UI explicitly
states that table collisions are not independently checked. Measured requires
**Save table measurements** while parked, binding height/footprint to that robot
frame. Actual base movement invalidates the binding. Switching without moving
preserves it. The 0.762 m height remains an estimate, not a measured confirmation.

## Authority and validation

Operator capabilities are negotiated on the arm and wheel adapters. Current-pose
wheel hold has its own token/session/model/epoch/pose-digest binding, including
enabled gripper targets; it never impersonates a certified carry pose. Changed
bindings, local feedback older than 100 ms, faults or arm error above 2 degrees
stop/disarm driving. **Setup → Guards → Movement authority timeout** sets one
shared Arms/Wheels budget from 100 to 2,000 ms (default 500 ms). It is saved
automatically and applied on reconnect; it cannot change a live session's
movement authority. Higher values tolerate longer remote delivery gaps but
permit a longer interval before stopping after lost updates. Transport buffers
and acknowledgement allowances scale within bounded limits. The adapters reject
an incompatible non-default budget. Other robot-local guards and physical
emergency-stop behavior are unchanged.

Mode/Start intents and results are versioned and bound to the current operation.
Late replies cannot enable or start an old operation. Preview is informational
and grants no execution authority. Start obtains fresh measurements and regenerates
or revalidates its route. Robot joint, collision, trajectory, contact, tracking,
and freshness checks remain independent of model output. Continuous joins use
the validated previous trajectory's entry velocity when checking acceleration;
the numerical velocity, acceleration and stopping-reserve limits are unchanged.

Camera buffers, animation and heartbeats stay outside Elmish. The observation
host and camera/canvas parents remain stable during navigation, resizing and
telemetry. Visibility choices, raw native actions and viewing angle are retained.
No confirmation, active operation, or movement authority is restored from disk.
Matching deployment reconnects read-only; physical commissioning remains with
the operator.

## Camera capture timing

Task snapshots wake all three camera workers immediately instead of waiting for
independent 5 fps preview ticks. Both stereo eyes are frozen before PNG encoding;
their actual SDK receive timestamps survive encoding and pipe/network transfer.
A bounded, whole-batch recapture handles transient skew. The robot independently
checks the full oldest/newest exposure range against the unchanged 150 ms limit.
This is image synchronization, separate from the remote link timeout. Native
camera freshness remains 500 ms, arm feedback remains 100 ms, and stale capture
or inference failures produce notifications without starting movement.

## Model gripper commands

The fine-tuned model emits unconstrained regression values. Before trajectory
planning, F# saturates only its two gripper commands to the normalized actuator
range: below 0 means fully closed; above 1 means fully open. Values within 0–1
are unchanged. Raw actions retain the exact original 32×16 values and indicate
when command bounding applies. Measured gripper state and arm joint targets are
never repaired or clamped by this conversion.

The robot independently repeats this conversion when checking the plan's target
binding, requires the `unit_interval_v1` marker for out-of-range predictions, and
still rejects any executable gripper position outside 0–1. Gripper speed,
acceleration, contact, tracking and all other trajectory checks remain unchanged.

Explicit One chunk / Continuous task intent authorizes both arms' native channels
through the existing session/token binding. Legacy policy controls retain their
parked-right-arm/gripper restriction. Neither command conversion nor prediction
can initialize motors or start movement; the operator must press Start.

## Model joint commands

Explicit One chunk / Continuous tasks correct model-predicted arm angles that
overshoot either native joint limit by at most **10% of that joint's complete
allowed range**. The value clamps to the actual limit, without widening it.
For example, a right elbow with a −150° to 0° range accepts −165° and commands
−150°; a prediction farther out rejects the entire chunk, including unused rows.
The robot model's exact radian limits determine the boundary.

F# performs this projection before retiming or choosing a stopped prefix. The
adapter independently recomputes it from the original 32×16 prediction and checks
the `range_margin_10pct_v1` policy, correction count, and resulting trajectory.
Both versions must advertise matching support. Raw actions keep the original
values; their heading reports the number of corrected joint commands.

This applies only to model predictions under explicit task intent. Measured
state, manual joint targets, saved/default poses, and legacy policy commands
remain strict. Nonfinite values reject the chunk. Every executed trajectory
sample must still satisfy the original joint limits, collision checks, speed,
acceleration, contact, tracking, and freshness checks. Motor samples are never
clamped after validation. The remote authority budget is unchanged.

## Observation lifetime

A task observation remains valid for 30 seconds from its original camera capture,
including image transfer, inference, path planning, independent robot validation,
and movement. This is separate from the configurable remote authority timeout.
Live camera updates do not make an older model input fresh.

Explicit tasks send their actual observation age to the F# planner. Full chunks
must fit the remaining lifetime with a one-second reserve; the planner rechecks
after geometry validation and otherwise generates the existing six-second
stopped prefix. The robot independently checks the budget binding and actual
remaining time again before starting. If transport or SDK validation made a full
chunk too late, it requests one freshly validated prefix without speeding up or
truncating an existing motor buffer.

If even that short move cannot fit, the robot retains hold and requests one new
capture/prediction under the original, still-live Start intent. The refresh is
bound to the current run and observation; duplicates, old replies, cancellation,
Freeze, mode changes, expired authority, faults, and the task time limit cannot
resume movement. Repeated capture expiry stops with a specific failure. Each
continuous move still discards unused actions and obtains fresh views. One chunk
holds until another Start. No timestamps are rewritten, and the existing camera, arm-feedback, contact,
tracking, motion and remote-link checks remain in force.

## Motion execution window

Task trajectories retain a 24-second full-chunk execution window and the existing
slow joint, gripper and hand-speed limits. This is separate from inference latency
and the configurable remote link timeout. Full predictions that fit are preserved.
A conservative joint/gripper travel-time lower bound skips unnecessary retiming
when the complete route is already known to exceed the window.

With explicit One chunk / Continuous intent, an overlong prediction instead uses
a **six-second stopped prefix** toward its first meaningful native action. The
planner scales progress to satisfy the same reserved velocity, acceleration and
hand-tip limits. It validates the entire executed path for collisions and the
selected table model. Joint predictions are first corrected under the model-only
10% range policy above; anything beyond that allowance rejects the whole chunk.
The corrected first meaningful target and every executed sample must satisfy
native limits. Nonfinite data anywhere, collisions, and other executed-path
failures still reject the operation. Older unmarked bounded-prefix requests
retain their strict selected-target and independently validated prefix behavior;
current explicit tasks always negotiate the joint-correction policy.

One chunk holds after that move and requires another Start for a fresh prediction.
Continuous retains only the current explicit run's authority, holds at each
endpoint, discards the unused prediction, then captures fresh views and measured
state. It does not start a background prediction while the arms are moving.
Expired authority, faults, Freeze, mode changes and disconnects still revoke the
run; a held endpoint cannot rearm it. Completion receipts bind the current plan,
so duplicate or late receipts cannot request another cycle.

The adapter advertises `bounded_task_prefix_version: 1`; execution requests and
plans bind `task_execution_policy: bounded_prefix_v1`. Python independently checks
the original prediction row, bounded scale, complete minimum-jerk positions and
derivatives, endpoint metadata and existing SDK collision/dynamics checks. Older
or incompatible execution support is rejected. Legacy reviewed controls keep
full-chunk behavior. No speed limit, local safety deadline or remote authority
budget is increased.

Actions visualization shows the actual accepted route. Raw actions retain all
original 32×16 values and identify when only a prefix is executed. Rejections
remain visible after their notification expires.

On 2026-11-02, a locally served prediction took 1.382 s for inference, but its
back-and-forth waypoints required at least 141 s of hand travel at the planner's
0.01 m/s limit, excluding the initial transition. Short prefixes avoid committing
to several minutes of instructions from old observations.

## Camera transport diagnostics

Routine arm status contains compact plan metadata, measured joints and targets.
The 120 Hz native positions, velocities and accelerations remain on the robot;
they must never be repeated in status replies. Task previews are sent separately,
once per plan. Repeating motor buffers can saturate a remote connection and delay
both telemetry and the independent camera transfer.

Task image capture still checks a fresh local feed and a five-second frozen-image
transfer window. A transfer-expired message reports the image age when the robot
receives the observation metadata; it can occur before model inference begins.
Small live JPEG previews and four native PNG policy images use different payloads.
A healthy live preview does not prove a large policy snapshot arrived in time.

## Continuous completion policy

The completion policy is saved as an optional `automatic_completion` preference.
Older workspace files default to **Stop / time limit**. Each run snapshots its
policy; it cannot change while active, and editing it during a pending Start
cancels that Start. Restarts restore the display preference without restoring a
run or movement authority. Late completion results cannot stop or complete a
manual-stop run. Neither changing this preference nor checking model health
initializes grippers, enables motors or starts a task.

The action model, existing time limit, fresh observation cycles, robot trajectory
validation, contact/tracking checks and remote authority budget remain required.
With manual completion, the action model is not asked to report task success; the
operator supervises and stops the task. No robot protocol or container change is
needed for this client-side selection.

## Native joint-limit failures

A native joint-limit error describes a predicted absolute angle, not a network
latency or speed limit. Errors identify the native joint, value, allowed range
and prediction step. On 2026-11-02, a chunk predicted right elbow values of
-2.625 and -2.640625 radians in steps 30 and 31, beyond the model's -2.618-radian
boundary. A legal early prefix can be executed while those unused future values
are discarded; fresh observations produce the next prediction.

F# and the robot adapter independently require the original selected target to
be legal, even if a small scale could hide its violation. Complete trajectories
and legacy policy requests continue validating all their requested targets.
No mechanical joint limit or sensor allowance is widened by prefix selection.


## Continuous inference

Continuous now generates fresh predictions during motion and joins independently validated prefixes without a required stop between them. A missed continuation ends in hold within the validated path. See [continuous inference and stitching](CONTINUOUS_INFERENCE.md) for timing, unchanged limits, diagnostics and verification.


## Desktop diagnostic logs

Use **Setup → Advanced → Diagnostics → Desktop log verbosity** to change the
level immediately. Information is the default. Debug adds inference and
planning progress, and Trace includes individual arm command round-trip
timings. Off stops collecting new desktop records.

Axol writes JSON lines to `%LOCALAPPDATA%\Axol.Controller\diagnostics\desktop.jsonl`.
Older files use numbered suffixes, with eight 4 MiB files and a 32 MiB total
cap. Records use UTC and desktop monotonic timestamps and include robot
generation, epoch, and request or plan IDs where available. The logger collects
operational metadata and selected robot timing fields. Writes run in a bounded
background queue, with a count recorded if events are dropped during a burst.

Information-level operator records distinguish an explicit pose Move from task
Start: `intent` records the destination, scene override and splay choice;
`parking_completed` records the retained intent and whether gripper initialization
was requested; `command_acknowledged` records the command kind, correlation ID and
transport result. They contain no images, task instruction text or authority tokens.
An acknowledgement confirms transport handling, not arrival: `MovingArms`,
`pose_complete` and the measured tracking result establish execution and arrival.

## Pose request handling

Move to VR ready / Table ready sends one pose request after parking and arm-hold preparation are acknowledged. UI refreshes and repeated preparation receipts do not resend the request. Preview remains a display-only request, including after a failed Move. A cancelled or failed move requires a fresh operator action.

Pose tracking stops retain the failing joint, measured and commanded angles,
error, trajectory sample/time, command step, feedback age and control-loop gap
before replacing the command with the measured hold position. These bounded
records are included in **Setup → Advanced → Diagnostics → Copy diagnostics**,
even when no task is running. A tracking stop still revokes movement authority;
it does not widen the 2° limit, retry or resume a trajectory. Pose failures report
the configured remote-link timeout rather than a hard-coded 500 ms label.

The UI reads the latest immutable arm-status snapshot without waiting for the
arm command mailbox. Fresh UI input goes directly to the independent authority
channel; only motion commands and connection lifecycle transitions use the
mailbox. Delayed status processing cannot age an otherwise fresh input sample.
Stop, focus loss and disconnect revoke the live feed immediately. During arm
movement, UI input age and delivery share the configured remote budget (500 ms
by default), counted from the original capture. Repeated heartbeats cannot extend
stale input. New Start still needs a focused input capture within 100 ms, and
expiry still requires explicit reactivation. Planning errors retain the original authority-loss cause and
bounded timing records instead of collapsing every failure into a network timeout.

Table ready uses half the ordinary planning pace: at most 0.05 rad/s
joint speed, 0.05 rad/s² joint acceleration and 0.01 m/s hand-tip speed. It retains
the same target, clearance search and complete independent trajectory validation.
This gives the compliant SDK controller more tracking time. The 2° tracking stop
remains active; a persistent error needs controller/mechanical diagnosis rather
than a larger tolerance. Pose diagnostics keep bounded 250 ms tracking samples,
including the SDK's last accepted target when its cache is available, before Stop
replaces the requested target with the hold pose.

Arm-channel loss is handled from both direct status events and the UI's sampled
status events. A timed-out channel clears pending operator authority and replaces
"Moving" with a reconnect notice. A single "Arm connection lost" notification
retains the exact cause and opens Setup. Pose Preview/Move remain unavailable
until arm feedback returns; selecting a destination and opening Details cannot
start motion. The managed SSH session and cameras may remain connected while
the separate arm channel is offline. Neither acknowledgement deadlines nor the
configured remote-authority budget are increased by this UI recovery handling.


## Scene height clearance

Setup → Advanced → **Scene height clearance: On** uses one measured tabletop
height plus **10 mm** as the minimum surface height for both grippers and both
elbows in the current robot-root/lift frame. For example, a 0.580 m tabletop
sets a 0.590 m minimum. The optional measured table footprint uses the same
height and remains available for modeling table edges. Existing saved enabled
states and tabletop estimates are retained; older files still default the guard
to Off. Reconnect restores no movement authority.

The guard uses six convex hulls extracted from the SDK collision meshes: both
gripper bodies and all four fingers. It also checks both elbow-link envelopes.
Finger hulls include both ends of sliding
jaw travel, conservatively bounding every opening without moving or initializing
the jaws. The profile includes the mesh hashes and a versioned geometry identity.
The status bar shows the lowest modeled part on each arm in robot-frame metres.
This readout uses measured joints, arm-link envelopes, and the full jaw travel.
Reproduce the fragment with `scripts/Export-GripperSurfaces.py` under the SDK
Python environment, passing the installed `axol_jelly.urdf` path. Mesh changes need
a new identity, matching app/adapter policy, fixtures and commissioning.

For One chunk and Continuous, F# IK may lift an affected hand by at most **30 mm**,
keeping its horizontal position within **1 mm** and orientation within **1°**.
When a predicted elbow is up to **15 mm** below the limit and its gripper already
clears it, planning can instead bring that elbow outward while keeping its hand
within **1 mm** and **1°** of the prediction. The repaired elbow needs 2 mm of
reserve above the normal floor at the waypoint. A vertical gripper correction
can be combined with elbow splay when both surfaces need it. If the first gripper
target needs more than 30 mm of lift, a stationary task can instead take a validated
partial approach to that first target while holding its measured jaws. The
approach still uses the full configured floor and stops for a fresh observation.
Other repairs preserve gripper commands and their ordering. The original prediction stays
available under Raw actions. The robot independently verifies each repaired row
against that prediction before accepting the smoothed/retimed trajectory. If a
row cannot be repaired, only the ordered safe prefix remains; discarded future
jaw commands are never skipped to. If no complete stopping prefix validates,
the robot holds. Preset and manual destinations stay exact and are rejected if
unsafe rather than being silently raised.

Both implementations check every trajectory sample and certify the intervals
between them with a conservative joint-displacement bound, subdividing close
intervals. The continuous join and the existing time-warp stopping path stay
within this certified route. Height, margin, geometry identity and policy version
are bound into requests, accepted plans and successor handoffs. Incompatible
adapters fail clearly. The live adapter checks measured joints and the next target
before issuing movement; violations retain hold and identify the lowest part.

Preview highlights the first low raw step in red and reports its part, height and
clearance. When numerical planning succeeds, a blue height-checked route appears
alongside the raw prediction with its own timing. A display-only calculation
never installs a robot plan or grants authority. Move/Start always uses fresh
measurements and independent robot acceptance. Changing the guard or estimate
invalidates previews and pending authority.

A pose already below the minimum needs **supervised recovery**; the guard never
forces an upward move through an unknown table edge. Before a supervised movement
trial, verify the **0.451 m tabletop estimate in the current lift frame**. The
10 mm clearance is relative to that estimate and does not compensate for an
incorrect height or robot model. Measured table mode retains its separate full
link/open-gripper-envelope checks and margins. Existing joint, speed, collision,
contact, 2° tracking, 100 ms local feedback, 50 ms loop-gap and configured remote
authority checks are unchanged.

Validation and Jetson timing: [surface guard verification](benchmarks/GRIPPER_SURFACE_CLEARANCE.md).


### Height-adjusted pose routes

Pose planning now attempts bounded upward detours for low interior waypoints,
including dips between otherwise-clear waypoints. Corrections preserve each
anchor's horizontal position within 1 mm and orientation within 1°, with at most
30 mm upward correction relative to the immutable original route. Extra interior
anchors are inserted where needed. The measured start and requested final pose
stay exact. Table ready can use the separately bound lift-first entry below;
other already-low starts require supervised recovery. An unsafe destination is
reported rather than silently changed.

The complete adjusted route is retimed and checked again against joint, SDK
body-collision, cross-arm, swept-corridor, measured-table (when selected), surface
height and between-sample clearance constraints. Robot acceptance remains
independent. Failed correction candidates are skipped without aborting the other
parallel candidates. Pose Preview shows the accepted route and reports an upward
detour when the selected route uses one. Move remains explicit; jaw commands and
local safety/authority limits are unchanged.


Validation of pose-height detours: 404 F# and 349 Python tests passed, with
Fantomas and the benchmark consumer build passing. Independent read-only SDK
acceptance validated the 40.6-second Table ready replay (4,873 samples, lowest
surface 0.476125 m) and a repaired low route (241 samples, lowest surface
0.463100 m). Both clear 0.461 m. No physical movement was commanded by these
checks. Reports: `temp/height-detour-fsharp-suite.log`,
`temp/height-detour-python-suite.log`, `temp/height-detour-sdk-validation.log`.

The updated Debug app was reconnected read-only and Table ready Preview completed
successfully from fresh live measurements. The panel shows the 0.461 m surface
minimum and "Preview ready". No Move, task Start or gripper initialization was
invoked during this rollout check.


### Set pose depth observations

With matching app and adapter builds, **Set pose → Preview** records a read-only calibration observation for either preset on a real robot. The video process uses the already-open ZED X Mini's rectified left and right images. It computes metric stereo depth once with OpenCV, checks disparity in both directions, and marks textureless or occluded regions as unknown. Regular tasks and wheel driving send no depth requests. The depth image stays on the robot.

Each observation uses the installed Jelly model's fixed `head_camera_left_optical` frame. In the arm planner's root frame its nominal centre is (0.104017, 0.025010, 0.938461) m and the camera looks 60° down. Camera and robot feedback must share the same monotonic clock. Arm samples must bracket the head exposure within 100 ms. The private cache at `/var/lib/axol-controller/pose-depth` retains the last 12 completed archives, including source and session identity, model ID, base frame epoch, measured joints, the depth map in metres, and its two source images. Unknown depth is zero. [Almond Jelly model](https://github.com/almond-bot/axol/blob/8b241006e44c3c42cee987493cb402ff9f639943/almond_axol/kinematics/urdf/axol_jelly.urdf#L1213-L1222)

Use `scripts/Audit-HeadCameraPose.py --capture <archive.npz> --jelly-urdf <installed-jelly.urdf> --profile <motion-profile.json>` to compare observed depth with the rigid gripper bodies at exposure time. The depth residual includes occlusions, background and differences between visible hardware and collision hulls. Establish correspondence on independently observed poses before using a residual to bound registration error.

**Table ready** on real hardware takes a new stereo exposure for each Preview and each Move. The adapter projects valid returns into 40 mm cubes in the arm model’s root frame. In Actions, blue dots mark occupied cell centres and the arm animation uses the same coordinate frame. When a requested VR ready or Table ready preview is rejected by geometry checks, the app illustrates a direct transition from the measured starting joints to the selected pose. The four-second animation is for inspection. Use the scrubber or Play / replay to examine it; there is no executable route or approved duration. The depth map stays visible and a red ring identifies the planner’s reported blocking cell when available. A failed Move does not start an illustration. Gaps have unknown depth.

When the direct sweep is obstructed, the app also tries sideways shoulder detours for either or both arms, returning to the calibrated Table ready destination. It searches pose routes with the observed cells as obstacles. Both the planner and the robot check the swept arm and open-gripper envelopes with an additional 10 mm margin. The observation is bound to this request, stationary base frame and measured arm posture. Stereo override review refreshes the capture after route validation and marks the new observation’s exact conflicts. Move takes its own exposure. The archived image pair is diagnostic only and cannot be replayed to authorize movement. A missing or expired capture blocks Table ready. The map supplements the selected table footprint and gripper height settings.

The former multi-step stereo and reduced-margin override UI has been replaced
by **Override table/depth checks** at the top of Set pose. Checked previews and
moves do not request depth and do not require a playback or clearance receipt.
Unchecked Table ready continues to use fresh depth and the configured scene
checks described above. Legacy review messages remain supported for compatibility.

### Table ready: one lift-first move

**Set pose** contains the preset cards and **Preview / Move**. Select
**Table ready** and use either action. If the current gripper surface starts
inside the clearance margin, the same planned route first lifts only the low
hand, stops and verifies measured clearance, then moves to the calibrated
Table ready pose with both grippers 101.6 mm above the recorded reference on SDK 0.2.37. A separate Lift clear action is no longer part of the main UI.
Preview shows the complete route and never enables motors. Move replans from
fresh feedback and explicitly authorizes both stages; it never initializes or
commands the jaws, starts a task, or automatically resumes after a stop.

The negotiated `lift_first_v1` policy is restricted to the exact Table ready
destination. It permits a bounded, non-lowering entry from at most **5 mm below
the estimated tabletop**; this is an explicit starting-pose escape exception,
not a reduction of the normal **0.461 m** surface minimum. It is intended for
supervised, observed non-contact starts near the table edge. A lower starting
pose, contact, an obstruction, or failed geometry validation still requires
local inspection. Camera views help assess the situation but do not supply a
calibrated table footprint or prove underside clearance.

The entry raises affected hands at most 30 mm, preserving horizontal position
within 1 mm and orientation within 1 degree. Already-clear arms remain fixed.
Its complete interpolation is certified above the starting surface envelope,
with only a 1 micrometre numerical allowance. It aims 5 mm above the normal
surface minimum. Before the second stage, measured feedback must clear the
normal floor plus 1 mm and show at least 8 mm lift. This internal waypoint check
needs no extra checkbox or operator action. A 5-second settling failure holds
and reports that measured clearance was not reached. After escape, the normal
strict surface guard latches and cannot reopen during that move.

F# composes and retimes both stopped stages. The adapter independently verifies
the complete path, SDK body geometry, cross-arm clearance, unchanged endpoint,
policy, request, model/session epochs, operator token, parked base frame, table
mode and surface identity. Measured table mode retains all full-link tabletop
checks. Off retains no independent footprint collision check. Ordinary tasks,
manual moves and other pose requests retain their original starting-floor rule.
Contact checks, the 2-degree tracking limit, 100 ms local feedback deadline,
50 ms watchdog and configured remote authority budget remain in force.

Read-only replay of the latest reported pose produced 4,749 samples over
39.567 seconds. The right-hand entry takes 3.725 seconds and raises its lowest
surface from 0.448068 m to 0.466100 m. Every subsequent sample clears 0.466100 m;
the exact Table ready endpoint's lowest surface is 0.506670 m. The installed SDK
accepted the complete path without motor drivers or movement. The Jetson live
guard measured p95 1.19 ms and maximum 1.30 ms over 1,000 checks.


Lift-first rollout checks: 415 F# tests and 369 Python tests passed, including
complete simulated two-stage execution, the measured-clearance waypoint barrier,
old-adapter rejection, unchanged ordinary-start rejection, stale bindings and
no gripper initialization in Preview. Fantomas, the benchmark consumer build,
and five fixed-size UI checks passed. Matching adapter source hashes were
verified after deployment. The live **Table ready → Preview** succeeded from
fresh robot measurements and showed **Preview ready · lifts clear first** with
all three camera tiles live. Physical Move was left to the operator; physical
completion has not yet been verified. Logs: `temp/retraction-fsharp-suite.log`,
`temp/retraction-python-suite.log`, `temp/retraction-final-ui-suite.log`,
`temp/retraction-sdk-validation.log`, `temp/retraction-deployment-verification.log`.


### Camera recovery and image-based clearance diagnostics

The video link renews short-lived robot-clock bounds from decoder acknowledgments.
A stale/uncertain clock makes frames ineligible for inference; it no longer ends
an otherwise healthy stream. Temporary transport failures receive three bounded
retries and retain a visibly stale image. Capture processes belong to the exclusive
session and stay open across these video reconnects. Disconnect still releases
cameras before restoring the robot service. The 900 ms inference age limit, 150 ms
inter-camera skew, motion authority and robot-local deadlines are unchanged.

The sender now limits delivered-but-unacknowledged packets to two, in addition to
its two-frame encoder queue. Socket writes alone do not establish delivery. Dropped
encoded work recovers at a keyframe. The Jetson uses 4 Mb/s constant bitrate with a
small virtual buffer; the previous QP ceiling forced roughly 1 MB packets on the
noisy live scene and overwhelmed the remote connection. Cadence still adjusts from
10 toward 5 fps. No high-rate work passes through Elmish.

Explicit diagnostics (`AXOL_VIDEO_INSPECTION_PATH`) export one synchronized native
four-view frame from the existing decoder and request a one-shot original-pixel
cache on the robot. This is disabled in ordinary launches and does not capture,
encode or transfer separate images for inference. The fixed robot cache is
`video-inspection` beside the adapter, overwritten on the next explicit inspection.
Live rectified stereo intrinsics and baseline accompany the same frame identity.
The SDK reports millimetres for the baseline; metadata converts that to metres.

The read-only November 3 check restored all three tiles, approximately 9–10 fps,
about 3.7 Mb/s and typical conservative frame ages around 300–400 ms, with zero
blank transitions. See `temp/vision-video-native.json` and its `.display.json`.
Matched originals prove the heavy image noise exists before compression. The
head stereo pair has a 49.980 mm baseline, but only 0.47% of the selected tabletop
region passed left/right consistency and only one point survived in the visible
tool region. The plane candidate was rejected. These images cannot certify a
10 mm full-gripper clearance, and no camera-to-robot registration was found.
Hidden surfaces and unreliable depth remain unknown. Improve/check illumination
and exposure, then repeat the synchronized depth audit and register camera/root
coordinates before using vision to authorize a complete swept route. The audit is
`temp/AnalyzeStereoClearance.py`; results are in `temp/vision-analysis`.

Fresh measured joints now put the right gripper's conservative lowest surface at
0.443677 m: 7.323 mm below the 0.451 m table estimate. This is below the unchanged
0.446 m lift-first starting bound, so Table ready Preview rejects before motion.
The error now identifies the side, measured surface height and starting limit.
The earlier accepted 0.448068 m fixture and its complete validated route remain
regressions; they do not authorize the changed current start. No guard is loosened
from an uncertain image, and no physical Move was performed during this check.

Validation for the camera/clearance diagnostic update: 420 F# tests passed;
373 Python tests passed in the complete adapter suite, followed by all 7 final
retraction regressions including the new 0.443677 m start. Fantomas, diff whitespace
checks and the benchmark consumer build passed. The extra Python rerun initially
hit the concurrent planner test-host DLL lock; it passed after the complete suite
released that host. No physical movement was part of these checks.

Final matching sources were hash-verified after read-only reconnection, with
one-shot image export disabled. A 15-second sampled live check delivered 9.62 fps
at 3.92 Mb/s; sampled conservative frame-age p50/p95 were 308/416 ms, with zero
blank transitions and a maximum observed presentation gap of 329 ms. This is a
sampled idle-video check, not a per-frame percentile or physical-motion trial.
See `temp/vision-final-live-verification.json` and `temp/vision-deployment-final.log`.

Depth validation now uses separate SDK mesh envelopes for the gripper body and
each finger, including the full jaw travel. This removes empty volume from the
older single oversized gripper box while retaining the 10 mm depth margin and
inter-sample swept bound. No depth returns are masked as robot self points:
40 mm cells may contain both robot and environment returns, and uncertain
camera/mesh correspondence cannot authorize deleting nearby obstacles.
### Source-pixel self filtering for Set pose

Set pose retains the native depth, rectified image pair, per-pixel mask and calibration decision together in the bounded capture archive. Regular task video and inference do not run this filter. The adapter renders the installed SDK **visual** gripper-body triangles at the measured exposure pose. Its z-buffer also includes rigid arm/wrist-camera occluders. Without measured jaw openings, the entire swept finger region and the space between the fingers are excluded from masking.

A mask needs matching model, mesh and camera identities, four distinct exposure-bound poses including held-out validation, and passing evidence on the current capture. On each rigid gripper the alignment policy requires at least 100 valid interior samples and 10% coverage, median signed depth within 1 mm, 95th-percentile absolute depth residual at most 3 mm, and a projected outline within 1.5 pixels of image edges at the 95th percentile in each of four sectors. These are commissioning criteria, not a claim that cheap stereo can always resolve 3 mm. An image edge alone does not identify the gripper.

Only an interior group of observed pixels at or up to 2 mm behind a matching modeled surface may be removed **before** voxelization. Foreground, unmatched, silhouette and unknown-jaw pixels are retained. One surviving environment pixel keeps its voxel occupied. A missing/mismatched/rejected report or failed live check keeps the original obstacle map. No self-filter decision changes the scene floor, tracking, watchdog, motion budget or movement authority.

`scripts/Validate-PoseSelfFilter.py --calibration a.npz b.npz --validation c.npz d.npz --output report.json --overlays overlays` runs against the installed SDK without opening motors. The script tests the documented transform as supplied, records each exposure's own camera identity, and returns exit code 2 on rejection. It never publishes an alignment or changes a camera transform. See `robot/pose_self_alignment.json` for the current, **rejected**, report.
