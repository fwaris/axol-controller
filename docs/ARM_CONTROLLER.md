# Arm pose and hold

The Windows app uses F# discriminated unions and Elmish messages. It connects
to a dedicated Python arm service through a separate SSH connection at
`127.0.0.1:8768/arms`. The supervisor supplies a session token. The arm service
binds only to Axol loopback, reads the installed settings, and uses the existing
Rust controller. No VR is required.

All numerical arm planning runs in the app's `Axol.Motion` F# library, using
pinned FsIK/FsMotion packages and the actual robot model. The robot independently
validates the returned trajectory before review and explicit Start. Planning and
collision-model inputs are described in [App-side F# arm planning](APP_ARM_PLANNING.md).
Remote arm authority uses the separate 500 ms channel described [below](#independent-remote-arm-authority); robot-local watchdogs remain unchanged.

## Operator workflow

1. Launch `scripts/Start-Controller.ps1`, open Setup, and Connect as usual.
   Connect reads arm positions; it does **not** enable arms or wheels.
2. Scroll to **Arms / Cosmos**. Check the workspace and supervise the robot.
   **Enable Arms / Hold** enables seven joints per arm and holds the measured
   pose. Gripper motors are excluded, avoiding jaw opening/calibration.
   Ordinary base driving stays locked while arm mode is active. The separate
   [preparation positioning workflow](TASK_PREPARATION.md) requires a verified carry
   pose and explicit positioning preparation/arming.
   Measured angles up to **0.2° outside a model limit** are accepted for
   enabling/holding and planning, covering the observed −0.030° elbow reading. Larger
   deviations are refused. The SDK still clamps targets to its installed
   limits, so enabling may make a small correction. This is an application
   allowance, not a manufacturer-specified tolerance. Planning projects a
   boundary reading to the nearest legal angle (for example, −0.030° becomes
   0.000°), matching SDK target clamping. The review message lists each adjustment. All generated
   starts, targets, and trajectory points satisfy the model limits. Planning
   alone does not move the robot; you still press Start reviewed plan.
3. Configure the server URL and model under **Settings → Cosmos** and save.
   From the robot’s Cosmos panel, enter a request such as “raise the left hand 5 cm and
   hold” and **Ask Cosmos**. Clarifications can be answered in the same input.
4. Review the proposal, then **Apply proposal / Plan only**. This computes a
   trajectory without movement. Review tip coordinates, all joint targets,
   and estimated duration before **Start reviewed plan**.
5. **Space / Stop** cancels movement and planning. Arms retain holding torque;
   wheels stop/disarm. Focus loss, text entry, UI expiry, stale telemetry, and
   connection loss also cancel movement. A new plan and explicit Start are
   required to move again. Disconnect tears down the SDK while preserving
   torque, then restores the previously running service. Arms may remain
   energized after disconnect; Stop is not a torque-off or power-isolation action.


## Raised training ready pose

Under Manual controls, **Preview training ready pose** shows a static, display-only
reference without enabling or moving hardware. **Plan training ready pose** uses
the existing saved-pose planner; first enable/hold explicitly, then review both
arms and press **Start reviewed plan**. Gripper channels are excluded.

The preset is a recorded, open-gripper working state from
[almond-bot/axol_pre_training](https://huggingface.co/datasets/almond-bot/axol_pre_training/tree/1c4ee3601114cf8e7ffd3ecf1e35ebb56f02ca56),
episode 0, frame 352 (5.867 seconds), rather than the episode's low initial state.
Its exact native arm angles and source revision are embedded with the matching
URDF identity. Compared with the initial state, model hand tips rise about
0.54/0.59 m and elbow joints rise about 0.075/0.105 m. Model tip heights are
0.560/0.614 m; these are robot-root coordinates, not measured table clearance.
Verify the actual tabletop and camera view on this setup before task operation.

Setup also offers **Training ready pose** as a start/return target for the matching
model. Selecting it never moves the robot. It remains separate from the SDK VR
baseline and captured measured poses; simulation and real host identities remain
separate. The existing trajectory, collision, stationary-base, freshness and
explicit Start checks apply. No automatic move occurs on Connect or Enable.

## Reset to the configured rest pose

After **Enable Arms / Hold**, click **Set VR baseline / Plan only**. This reads the
installed SDK rest angles and any saved `teleop.rest_pose_left/right` overrides.
The hardware target is the SDK IK worker's settled VR startup pose, not just these raw angles. Both arms are included; grippers are excluded. Review all joint targets and the
duration, then press **Start reviewed plan**. After completion, request a hand
translation and plan it from the fresh measured rest pose. Reset never starts
automatically. The app plans against the exported SDK model and reset configuration.

Reset uses a slow quintic joint return with the existing joint, velocity,
acceleration, tip-speed and cross-arm limits. For SDK capsule overlaps already
present at the start, every reset sample must preserve or improve that starting
clearance (one micrometre numerical tolerance). Other pairs retain their normal
clearance floors, and the endpoint must pass all original floors. Ordinary plans
retain their existing collision checks. If these conditions cannot be met, reset
is rejected without a startable plan.

Real reset execution uses the installed SDK ContactWatchdog with the configured
positive reset torque threshold (6 Nm fallback when teleop disables its guard).
Missing/invalid torque feedback or a contact trip faults and stops the plan,
retaining holding torque; inspect before reconnecting. The base, focus, epoch,
freshness and explicit Start interlocks also remain active. External obstacles
are not modeled, so check both arms' workspace before starting.

Validation on 2026-10-07: 93 .NET tests and 84 adapter tests; Fantomas. A numerical
run on Axol's installed SDK, using the reported straight-arm snapshot, accepted
the rest trajectory (919 frames, 7.65 s). FsIK then accepted a left-hand +50.8 mm
translation from that rest target (9.9083 s, measured FK delta +50.7970 mm with
0.000316 mm forward error). This was offline planning only; no motors were
enabled or moved by the verification. Current measured poses are revalidated
when the operator requests a plan.

## Individual joint control

Open **Setup → Advanced → Joint controls** or **Set pose → Advanced → Joint controls**.
Use **Enable joint controls** in the panel to park the base and prepare current-pose
arm hold without navigating away. Selecting Arms also prepares this hold. A short
status explains any unavailable controls. **Step per click (degrees)** is the
signed angle change requested by each − / + click: 1 means 1°, and 0.5 means half a
degree (default 1°, maximum 5°).
Each − / + click explicitly requests one joint nudge: plan and independently validate
from fresh robot measurements, execute the accepted step, then hold. There is no
separate Start or review checkbox for nudges. Other joints and grippers retain their
held positions. No Cosmos request is needed.

A fixed-height bottom status area shows Planning, Starting, Moving and failures;
long messages scroll inside that area. Pop-up notifications appear at the bottom
right above Freeze / Hold. The activation slot, step field and fixed joint-button
columns retain their positions across status, error and telemetry updates.
Additional steps are disabled until completion; clicks do not queue or accumulate. The session-local intent is bound
to the robot generation, epoch, model, requested joint/delta and scene settings.
Only a matching plan after the planning acknowledgement can start, exactly once.
Stop, Freeze, focus loss, mode/session changes, scene edits, failures or an expired
30-second waiting intent cancel the pending step; late replies cannot restart it.
The ordinary plan-only API and reviewed Start remain available for other arm tools.

Joint steps use a smooth joint-space trajectory with the same velocity,
acceleration, tip-speed, collision, stationary-base, and expiry checks as other
plans. A requested target outside the model limits is rejected. The existing
0.2° measured sensor allowance applies to the planning start, not to expanding
joint travel or suppressing SDK faults. Individual joints are operator controls;
Cosmos still supports only the proposal types below.

Supported Cosmos proposals are hold-current, move-both-arms-to-saved-pose, and translate
one hand by up to 10 cm while preserving orientation. Translation coordinates
are relative to the URDF robot root: **forward, left, up**, in metres, not a room
frame. The other arm stays fixed. Rotation, model-generated joint commands, object reaching,
grasping, pick/place, and world-fixed holding are rejected in this release.

Pose and Cosmos settings persist in `%LOCALAPPDATA%\Axol.Controller\poses.json`.
Poses are associated with the robot host and SHA-256 of the SDK URDF. Simulation
uses a distinct identity so simulated poses cannot be selected for real hardware.

## Cosmos

Default OpenAI-compatible endpoint: `http://127.0.0.1:8000/v1`.
Default served model: `nvidia/Cosmos3-Edge`. Save an alternative URL/model in the
arm panel. The app does not launch a model server. The server must support
`response_format: json_schema`; malformed, unsupported, or oversized replies
are rejected. Recent camera snapshots, when available, provide context only.
They are not calibrated obstacle clearance or 3D target measurements.

Structured proposals set `chat_template_kwargs.enable_thinking=false`, using
[NVIDIA's documented non-thinking mode](https://huggingface.co/nvidia/Cosmos3-Edge#vllm)
with the JSON schema. The workstation's manually started container is
`cosmos3-edge-axol`, serving the existing model directory read-only and offline
on Windows loopback port 8000. It accepts up to three images per request for
the head and wrist views and has no automatic restart policy. To start it:

```powershell
docker desktop start
docker start cosmos3-edge-axol
curl.exe http://127.0.0.1:8000/health
```

**Copy Cosmos chat** copies the full retained conversation, including replies
above the six messages currently shown. **Clear Cosmos chat** clears the input,
conversation, and current proposal. A late reply to a cleared request is ignored.
These actions keep the robot connection, arm state, and saved poses unchanged.

Literal requests such as **raise left hand 2 inches** or **lower right hand 1 cm**
are parsed locally into typed proposals, with an explicit local-source label.
They bypass inference, preserve exact units, and still require Plan, review,
and Start. Compound or ambiguous requests continue through Cosmos.

Numeric inch distances are converted to metres before inference. For an explicit
raise/lower request with one metre distance, the numeric schema preserves that
distance rather than letting the model round it (2 inches = 0.0508 metres).
The model supplies a proposal; the app's F# planner checks reachability and
collision geometry, followed by independent robot acceptance. Rejected malformed replies include a bounded excerpt of Cosmos's
response in the chat, which can be copied for troubleshooting.

Cosmos returns a typed proposal, never joint trajectories or motor authority.
Numerical route search, IK and retiming run in the app, with bounded parallel
preparation work. A separate authenticated reverse SSH channel carries model
inputs and complete trajectories. The robot retains final SDK acceptance and
local execution checks. Missing planning service, cancellation or an invalid
result leaves no startable plan. Stop cancels outstanding work and retains hold.

## Limits and lifecycle

Targets run at 120 Hz through the installed 240 Hz Rust controller with its
150 ms watchdog. Planned joint velocity/acceleration limits are 0.1 rad/s and
0.2 rad/s²; gripper-tip speed is at most 0.02 m/s. Translation post-validation
requires at most 5 mm position/path error and 5° orientation error. Measured
joint convergence must be within 2°; failures cancel and hold.

The app imports the robot URDF, full-link/open-gripper envelopes and calibrated
SDK collision capsules. It validates complete retimed paths; the robot repeats
independent geometry/SDK checks before accepting them. Confirmed table geometry
also constrains preparation unfolding. Objects, people, cables and loads outside
that model remain operator responsibilities; external collision perception is
a future extension. See [the model contract](APP_ARM_PLANNING.md#inputs-and-model).

Commands use per-connection generations, increasing sequence numbers and
motion epochs. Only one client owns the arms; the F# transport keeps one pending
command and one unacknowledged command. The sender never refreshes an expired
UI timestamp. A robot-local interlock confirms fresh stationary/parked base
status before enabling and throughout execution. Reconnect returns read-only
and cannot revive old motion.

The manual supervisor stops `axol.service` only after idle/ownership checks.
It inherits the session lock into workers and refuses restoration while any
controller or worker remains. If arm shutdown times out or fails, it retains
the recovery state for inspection instead of restarting a competing owner.
`-RestoreAfterCrash` requires confirmed teardown. No boot, calibration, SDK,
gain, or fault-reset changes are made.

## Validation

`scripts/Start-Controller.ps1 -Simulation` starts the base, cameras, and arms
with a shared interlock. It exercises all app controls without hardware.
`dotnet test Axol.slnx -c Release` covers protocol, proposal validation, HTTP
camera context, UI review gates, expiry, reconnect, and transport loss.
`.venv/Scripts/python.exe -m unittest discover -s robot/tests -v` covers
planning limits, stationary-base exclusion, command rejection, stop/hold,
watchdogs, and restoration refusal.

Hardware commissioning remains necessary: support/check the arms, verify
measured signs, enable holding first, test tiny translations individually,
verify stopping and disconnect behavior, and measure tracking under the actual
load. Development tests do not enable physical motors.

The bundled simulator URDF is from the MIT-licensed
[Axol SDK revision 823cc3b](https://github.com/almond-bot/axol/tree/823cc3b5a6f0e64c733ecf815e8178c917c389ae).
Its license is retained in `robot/AXOL_SDK_LICENSE`. Hardware uses the installed
SDK's model and planners; [Axol documentation](https://docs.almond.bot/) is the
upstream reference.


## Arm-channel acknowledgement timeouts

Stationary arm commands/status have a bounded 3 s acknowledgement deadline to
tolerate SDK startup and planning-related delays. Read-only status and task-status
pulses retain that 3 s reply wait during movement as well. Start, legacy movement
pulses and other moving-phase commands retain the negotiated acknowledgement
deadline (750 ms with the default 500 ms remote budget).
Remote arm movement authority has a configured input-to-robot budget (default 500 ms), renewed on a
separate authenticated channel; SDK watchdogs, telemetry limits and explicit
Start requirements are unchanged. No timeout retries a command or
reconnects automatically. Errors identify the command, phase and deadline;
disconnect/reconnect the complete session before planning again.

The base and arm channels are separate: Session Ready with ArmsOffline means
the base session remains connected, while arms have no usable telemetry or
startable plan. A canceled arm channel can retain arm holding torque. Editing request text suspends manual arm authority. Switching windows also suspends manual arm authority, except for continuation of an executing default-pose move. Numerical planning may finish while suspended. Explicit Stop or Space cancels planning. These Stop events do not themselves request a transport disconnect.

Regression checks cover 1.1 s status/task-pulse replies during movement, replies
beyond 3 s, ongoing independent heartbeat delivery, and the unchanged 750 ms
deadline for motion commands. Separate simulated-robot tests verify that stale
input still stops movement and fresh input cannot restart it. These tests never
enable hardware.


## Historical implementation and commissioning notes

The following dated records describe earlier implementations and numerical or
physical checks. Current planning runs in `Axol.Motion`; see the current model
and acceptance contract above. Earlier successful VR-reset trials do not imply
that today's configured endpoint passes: the current imported SDK profile rejects
that endpoint for about 1.9 mm of elbow/base clearance shortage, while the
recorded training-ready target passes. Collision floors are unchanged.

### Settled VR startup baseline

VR startup constructs `IKWorker`, calls `_settle_rest_pose`, updates its rest
angles, and computes the startup trajectory to that settled pose. The configured
rest is only the seed. Settling holds the original hand poses and optional elbow
hints while balancing manipulability; the worker then pins its preferred posture
to the result. Sources: the installed SDK 0.2.17 `teleop/config.py`,
`teleop/worker.py` (`IKWorker.__init__`, `_settle_rest_pose`, `run_ik_worker`), and
`teleop/teleop.py` shared settings loader. Upstream:
https://github.com/almond-bot/axol/blob/v0.2.17/almond_axol/teleop/worker.py

The controller now invokes that SDK settling method using numerical dependencies
only, without creating VRTeleop or owning the motor bus. It loads both teleop and
kinematics settings through the same SDK `load_store/shared_config` paths and
caches the result within the planner process, returning copies to callers. There
is no silent raw-angle fallback in real mode if settling fails.

Observed on Axol, 2026-10-07 (degrees, shoulder_1/2/3, elbow, wrist_1/2/3):

| Pose | Left | Right |
|---|---|---|
| Raw configured rest | −9, 0, 0, +18, 0, 0, −9 | +9, 0, 0, −18, 0, 0, +9 |
| Settled VR baseline | −12.7026, ≈0, ≈0, +25.9284, ≈0, ≈0, −13.1088 | +12.7026, ≈0, ≈0, −25.9283, ≈0, ≈0, +13.1088 |

These values are diagnostic observations; the target is recomputed from the
installed SDK and saved settings, not hard-coded from this table.

Real sessions require **Set VR baseline / Plan only → review → Start reviewed
plan** before other arm plans. Planning alone does not establish the baseline;
successful reviewed execution does. Stop preserves an established baseline;
reconnect clears it. Later plans start at fresh measured joints, rather than
pretending the arms remain at rest. The baseline is also passed to SDK planning
as its preferred posture after worker restarts. FsIK retains bounded local
solving from the measured seed; this does not add a posture objective to FsIK or
force the robot back to rest before every movement. Simulation uses its existing
initialized posture and nominal default rest without requiring the hardware SDK.

Numerical verification accepted recovery from the reported straight-arm pose to
the settled baseline: 1,020 frames, 8.4917 s. A following FsIK left-hand +50.8 mm
translation passed independent SDK checks: 8.4833 s, tip delta +50.7974 mm with
0.000295 mm forward error. All checks were offline; no physical movement was
performed. The rest-specific recovery bounds and contact guard remain required.


The requested +100 mm left-hand translation also passed from the settled baseline
with the right arm fixed: planned duration 13.9333 s, FK displacement +99.9984 mm
up and 0.000219 mm forward. These durations describe motion playback, not IK
solve latency. Final validation: 96 .NET tests, 86 Python adapter tests, Fantomas.


## Disarmed base acknowledgement deadline

A base reply timeout ends the managed session, including its arm and camera
channels. Previously every non-Arm base reply had a 1 s deadline, even while
the wheels were disarmed and the operator was enabling arms. Disarmed base
replies now have a bounded 3 s deadline. Armed base replies retain 1 s, explicit
wheel Arm retains 10 s. Manual wheel input and arm remote authority use the shared session timeout
(100–2,000 ms, default 500 ms); navigation retains 150 ms. Robot-local
servo and feedback checks remain unchanged. No command is retried, queued as a backlog, or automatically resumed.

Timeout errors now identify the base command, armed state and deadline. Copied
arm diagnostics include the session message, session error and base transport
error, with session transitions retained in the event history. The small encoder
boundary readings do not themselves disconnect a session.

Regression coverage: 1.5 s disarmed replies remain connected, disarmed replies
beyond 3 s disconnect, and armed replies still fail at 1 s. Final .NET validation:
100 tests passed; formatting checked with Fantomas.


Hardware connectivity verification on 2026-10-07: a real, disarmed base and
read-only arm session remained Ready for 90.1 s, with 1,767 base updates and
ArmsConnected/ReadOnlyArms at completion. No wheel Arm, Enable Arms or Start
commands were sent. The session then disconnected orderly and restored
axol.service. This verifies idle connectivity; arm-enabled movement still
requires an operator-supervised trial. Complete Python adapter suite: 86 passed.


Baseline workflow update (2026-10-07): the plan status, full preview and always
visible Start reviewed plan button are immediately below the arm controls.
Start remains disabled until a validated preview exists. The baseline button
no longer depends on the unrelated manual joint-step field. A keyed preview
container preserves editable-control focus across plan-status changes.
Simulated transport coverage verifies focus loss during planning preserves
numerical work but revokes authority, and explicit Stop still cancels it.

The latest recorded real pose (right joint 3 approximately 1.3593 rad) fails
the direct reset's starting-clearance recovery check: `SDK reset worsens
starting clearance; use guarded teleoperation recovery`. No physical move was
executed. A collision-aware SDK alternative was investigated offline; the
corrected remote evaluation rejected it with `Plan cannot meet conservative
motion limits`. The
production clearance checks remain in force, and there is no startable reset
plan for this recorded pose from either tested path. Validation: 101 .NET
tests and all 86 Python adapter tests passed; Fantomas left all five changed
F# files unchanged.


Native SDK reset integration (2026-10-07)
---------------------------------------
The real Set VR baseline action now reuses IKWorker's settled rest pose and
compute_reset_trajectory with the saved teleoperation and kinematics settings.
It supersedes the direct reset interpolation and conservative reset retiming
described above. Ordinary hand translations, saved poses and manual joint steps
retain their existing planning limits and validation.

The native reset uses the SDK collision-aware projection and command-step guard,
rather than the additional application's monotonic-overlap recovery rule. Its
samples remain finite and within commanded joint bounds; only the existing 0.2°
boundary allowance may be projected to a legal joint boundary. Playback uses the
SDK VRTeleopCore one waypoint at a time, at most once per 120 Hz time slot. It
never skips forward after a delayed tick. Native resets have a 30-second cap.
The configured SDK motor tracker ceilings are used so the core can follow reset
commands. Other planned trajectories still have 0.1 rad/s, 0.2 rad/s² and 2 cm/s
tip limits. Simulation retains its conservative interpolated reset.

Connect stays read-only. Enable Arms holds the measured pose. Planning does not
move or initialize the baseline. Start requires a reviewed current plan, fresh
operator authority, fresh telemetry and a stationary base. Stop cancels SDK
playback and retains measured hold. A reset contact trip enters SDK gravity
compensation, reports a fault and requires explicit operator recovery; it never
automatically restarts. Grippers are excluded from motor ownership and do not
open, unlike native VR's optional gripper ramp.

Commissioning: the standalone SDK physical trial completed the 259-waypoint
reset in 2.1583 seconds with a measured worst joint error of 0.4013°. It left
the arms holding and restored axol.service. The new app numerical planner was
then checked on Axol from the same starting joints: the 2.1583-second reset
and settled endpoint passed, including projection of a −0.080° left-elbow
sensor boundary reading. No additional physical movement was made during
app integration. Adapter regression suite: 90 tests passed.

Final integration validation: 101 .NET tests and 90 adapter tests passed.
Fantomas left ArmView.fs unchanged. The new planner and HardwareArms SDK
playback were exercised numerically on Axol: 259 frames, zero endpoint
error relative to the validated target, and cancellation cleared the SDK
reset core. The desktop DLL's embedded planner/server hashes match source.


Arm workflow simplification (2026-10-07)
--------------------------------------
The native VR baseline reset is now optional. Hand and joint plans start from
the robot's latest measured pose, with all existing SDK/FsIK trajectory checks.
A completed reset still supplies the SDK posture preference for later plans.
Planning alone does not move or mark the reset as completed.

Typing and window deactivation retain idle previews and numerical planning,
while clearing movement authority and discarding any pending Start command.
After Move is requested for a default pose (including Table Ready), switching windows allows parking, planning and execution to continue. The desktop tracks the arm session and operator token during preparation, then checks the accepted plan against robot telemetry during execution. Keyboard driving and manual lift controls still suspend on focus loss. Explicit Stop/Space, disconnect and session loss
still cancel plans; returning to the app never resumes movement automatically.
Robot-side freshness, stationary-base exclusion and start-pose comparison are
unchanged. UI planning buttons use connection/arm phase rather than flickering
disabled on a delayed telemetry update; the robot validates its current readings
before accepting the request. Pose capture still requires fresh measured joints.
Planner selection is available with a reviewed preview; it affects future
planning requests, never changes the current preview or starts motion.
The arm panel now explains unavailable controls and identifies already-enabled
arms. Clear-workspace confirmation remains required for enable/start controls.

Native reset planning now leaves the inherited realtime CPU before JAX work,
using the SDK IK core (or a background core when IK and realtime overlap).

The operator-controlled compact carry and table-aware training-ready preparation workflow is documented in [Task preparation](TASK_PREPARATION.md). It uses separate positioning authority; ordinary wheel arming remains locked in arm manipulation.


## Independent remote arm authority

The client and adapter negotiate authority protocol version 1 with the session's configured 100–2,000 ms
budget. Updated clients require matching adapters. The existing `/arms` socket
continues to serialize commands and acknowledgements; `/authority` uses its own
authenticated socket on the same forwarded port and cannot claim motor ownership.
Its 20 ms sender and reply reader run independently. A slow Start acknowledgement,
preview reply, or clock acknowledgement does not gate heartbeat delivery.
Read-only arm status requests and `task_pulse` use a bounded 3-second reply wait in every phase,
so a delayed status packet does not tear down the independent authority channel.
This wait never renews authority: input expiry and faults still stop the robot.
Move/Start command reply deadlines retain their negotiated allowance. Under the
required independent-authority protocol, `task_pulse` only checks the current
run/lease and retrieves feedback; it cannot renew movement authority. This fixes
the task-only 750 ms disconnect seen after a successful continuous trajectory
start. Replies taking at least 500 ms are logged at Warning level, without wire
payloads, so delayed command traffic remains visible at normal logging verbosity.
A reply exceeding 3 seconds still closes the arm channel without retry/rearming.

### Timing inventory for the workstation–Jetson control path

| Owner | Timer or message | Purpose and behavior |
| --- | --- | --- |
| Network transport | QUIC peer keepalive (controller setting), LiveKit/WebRTC connection maintenance, WebSocket pings on local adapter sockets, SSH keepalives on SSH sessions | Detect broken connections or maintain a session. These packets carry no motion grant. |
| Arm control service | Normal status polling after commands, nominal 20 ms between replies and the next request | Reads measured state, faults, plan receipts and queued task feedback. Every accepted-session control ACK from the updated adapter carries its monotonic clock. The desktop no longer schedules a separate 100 ms task pulse. Older clients can still send one. |
| Active arm motion | One lease per explicitly started motion | Eligible status, observation and prediction requests can carry the current grant ID, source epoch, capture age and bounded deadline. Only a matching, unexpired grant on the current generation can advance. A bare action chunk, cached plan, video packet or transport ping grants nothing. |
| Independent arm channel | Rust checks every 20 ms | With a confirmed renewal on the control stream, the next piggyback becomes eligible at one quarter of the configured budget. Dedicated sends continue while control replies arrive. Only an acknowledged standalone renewal suppresses duplicate standalone sends for one quarter of the budget from its send time. Unconfirmed fallback sends retry on the 20 ms tick. Explicit Stop bypasses suppression. Revocation is retried until acknowledged. Idle clock probes occur at most once a second if ordinary replies stop supplying clock samples. Older adapters use the independent path. |
| Base, wheels, lift and supervised navigation | Base service samples or polls on its 20 ms cycle | Deadman and bound navigation input apply to the base independently of arm commands. The Jetson enforces the associated command and maneuver deadlines. |
| Robot-local motor control | Arm execution at 120 Hz, SDK arm command watchdog at 150 ms, base controller and hardware watchdogs | Detect lost actuator updates, tracking and feedback problems even on a healthy network. |
| Task coordinator | One pending deadline per run | Task time limit, observation/prediction retry, completion verification and the 70-second visualization request expiry share one one-shot service timer. The Elmish coordinator consumes the wake and rechecks the run. The Jetson separately enforces its execution deadline. Mode parking awaits a fresh arm status event. |
| Desktop presentation and input | 20 ms keyboard/focus capture, native resize input sampling, 100 ms telemetry/camera presentation, preview rendering up to 60 Hz | Sample manual intent or display the latest data. Preview review completion still requires actual UI playback. None sends a task keepalive. |

Each explicit Start creates a unique authority ID bound to that request's motion
epoch and arm-session generation. Ordinary plans, preparation raise/unfold,
reviewed policy segments and task starts/returns all use this mechanism. The
original Start epoch remains the heartbeat binding when task setup advances the
control epoch internally. Ordinary command generation/sequence/epoch checks are
unchanged.

For managed Jetson sessions the controller sends heartbeats and acknowledgements using reliable ordered QUIC control channels 1 and 2 or reliable LiveKit control data. A private local socket connects the authenticated transport bridge to the Rust grant receiver. The motor executor consults that process before dispatch and issues the SDK hold on expiry or service loss. The legacy SSH path uses the Python receiver. Grant deadlines use the Jetson monotonic clock and retain their original value across retransmissions. The deadline trace records the sequence, Windows send time (Unix milliseconds), Jetson bridge and Rust receipt times, and the remaining budget when checked.

On Windows, QUIC and LiveKit share the Rust Tokio heartbeat timer and the existing authority channel. For an explicit VR Ready, Table Ready or Table Ready Splayed Move, the request ID identifies the grant. The backend issues a fresh heartbeat for that move independently of UI repaint and binds the execution receipt to its plan ID. Completion, failure, Stop and session loss end the grant. Manual controls and other starts continue to depend on fresh operator input.

New explicit Start requires a focused UI capture no older than 100 ms. Manual
arm heartbeats use the configured remote budget for input age as well as delivery. A
conservative monotonic robot-clock estimate with a 5 ms reserve sets an absolute
deadline at most the configured remote timeout after that capture; time in transit consumes the budget.
Robot checks independently require input age plus remaining lease time to fit
that same budget, rejecting excessive deadlines. Expired, queued, superseded or old-ID
packets cannot extend or revive expired authority. Clock replies have one pending
latest-only slot, and network writes use the selected remote timeout. Stop/focus revocation is
latched for the current ID, including when revocation arrives before Start. A
fresh capture alone cannot resume movement; a new reviewed explicit Start is
required. Channel loss stops movement and retains joint holding torque.

Only the remote operator-authority budget changed. The robot's 50 ms servo-gap
guard, 100 ms measured-feedback freshness, 2° tracking tolerance, SDK's 150 ms
watchdog, collision/limit/speed checks, base interlock, and navigation deadlines
remain unchanged. The local 120 Hz servo continues feeding the SDK independently
of the remote connection. Reconnect starts read-only.

Regression tests cover exact 500 ms expiry, packets delayed in transit, old and
revoked IDs, authentication/ownership, replay, blocked acknowledgement writers,
channel loss, full simulated motion with 350 ms control-reply delay and 280 ms
heartbeat RTT, and Stop during a delayed acknowledgement. These tests do not
enable physical motors.

### Remote link configuration

`ConnectionSettings.RemoteTimeoutMilliseconds` defaults to 500 for older
settings files and must be 100–2,000 inclusive. Setup saves changes only while
disconnected; reconnect applies the same value to the managed arm/base processes.
The supervisor passes `--remote-timeout-ms` through the shared
`AXOL_CONTROLLER_REMOTE_TIMEOUT_MS` environment. Both adapters validate it before
accepting authority. The base advertises `remote_timeout_version: 1` and
`remote_timeout_ms`; `/authority` advertises the matching `budget_ms`. Clients
reject mismatches, with legacy base timing accepted only at the 500 ms default.
No timeout choice, persistence, or connection restores an old motion grant.

The wheel watchdog and absolute input deadlines use this budget. The bounded
outstanding request/reply capacity scales from 32 at 500 ms to 107 at 2,000 ms;
movement acknowledgement timeouts have a bounded margin. The independent arm
publisher uses the same budget for ongoing UI snapshot age, grants and network
sends. These consume one shared interval from input capture; repeated heartbeats
cannot restart it. New Start still requires a 100 ms focused capture. Robot
feedback, servo timing, tracking, collision and contact limits do not change.


### Simple Set pose scene override

Set pose has one **Override table/depth checks** checkbox shared by **VR ready**
and **Table ready** (including **Splay elbows**). Preview remains optional and
motor-free. Move parks the base, holds the measured joints without initializing
jaws, plans a fresh route, and executes that route under the explicit Move intent.
The separate stereo review/approval and elbow recovery controls are removed from
this panel.

The unchecked default retains normal scene validation. Checked, the exception
omits estimated table footprint, height-floor and depth obstacles for that pose
only. It also removes the inferred endpoint-based forward ceiling and the
starting-gripper no-lowering rule. Compact forward sweep remains a ranking
preference. Side/rear corridor, physical arm floor, self-collision and open-jaw
cross-arm checks remain enforced. Preview reports the actual finite swept bounds. It does not change task settings. VR ready and ordinary Table ready keep their fixed targets. Splayed Table ready
retains height-dependent endpoint selection from the validated scene setting,
with 15 mm settling reserve above the live floor; an override does not certify
clearance along the route. Both planner and adapter bind
`set_pose_scene_override_v3` into the accepted plan and preview. Unsupported
adapters reject it. The checkbox clears on disconnect and cannot change during
planning or movement; changing it discards the old preview.

Joint limits, self-collision and trajectory validation, speed/acceleration limits,
SDK contact checks, two-degree tracking, local feedback/watchdogs, remote movement
authority, stationary-base interlocks and Freeze remain active. This checkbox is
not a tracking-only or unconditional movement mode. No scene override resumes a
stopped plan or authorizes task execution.


### Congested remote-link budget, 12 November 2026

The supported setting now extends to 2,000 ms; legacy defaults remain 500 ms.
The recorded cup-task interruption had a 1,070.65 ms authority arrival gap, with
16.85 ms UI age in the late packet. The prior lease had 589.44 ms remaining at
its preceding receipt. A 2,000 ms capture-based budget covers that recorded gap
without substituting receipt time or reviving an expired lease. This is a shared
Arms/Wheels session setting and applies on reconnect. It also allows a longer
interval before stopping on remote link loss, up to the selected budget; it
does not guarantee delivery or manipulation success. Fresh explicit Start/Arm,
focus revocation, robot-local 50 ms loop / 100 ms feedback checks, tracking,
contact, collision, observation lifetime and the eight-second / 30 mm task
limits remain unchanged.


### Single-arm joint controls

From **Robot → Joints**, select **Set up single-arm control** to open Recovery. Physically support the arm to be
released, confirm the support, and select **Release left arm** or **Release
right arm**. The release also applies to that arm’s gripper. Keep the released
arm secured. The app reconnects telemetry after confirming the release.
Open **Robot → Joints**, select the powered arm, and click **Enable left hold**
or **Enable right hold**. Use the joint step buttons on that side. Use
**Reconnect arm telemetry** in Recovery to retry a failed read-only connection.

The robot opens separate SDK connections for the powered arm and the
released arm's telemetry. It checks which channel each connection exposes
before selectively releasing torque or opening single-arm controls. Joint
commands omit the released side.

The current planner and execution monitor require fourteen measured joint
angles. A right WRIST_3 startup ambiguity can therefore block left joint
controls even when all seven left joints report healthy feedback. A diagnostic
on SDK 0.2.48 can check stationary cross-arm clearance using the other six
right joints and the space occupied by the wrist and open gripper through a
full rotation. A stationary result cannot certify a moving or stopping sweep.

When those thirteen readings are available, **Robot → Joints** displays them in
their own arm rows as a startup snapshot. The unresolved WRIST_3 shows a dash.
**Retry telemetry** requests fresh measurements. A snapshot expires from the UI
on reconnect or disconnect and cannot enable hold or start a step. Moving the released arm or losing its feedback
stops movement and retains the powered arm's hold. Tasks, poses, wheels, lift and gripper initialization
are blocked. **Restore both-arm controls** returns to read-only reconnect;
enable hold explicitly to power both arms. A new robot session starts in
normal read-only mode. Hardware use requires supervised commissioning.

### Verified stationary wrist startup reference (SDK 0.2.43)

An optional private root-owned `/var/lib/axol-controller/wrist-startup-reference.json`
can restore the **in-memory** right WRIST_3 end-stop reference for one explicitly
commissioned, stationary startup posture. No motor firmware, encoder zero, SDK
source, torque state, model geometry, limits, watchdog or motion authority is
changed. Connect remains read-only; Preview and Move remain separate.

The November 12 bootstrap comes from retained observation
`5269aac9-81a3-4fa7-aff9-31a63d0fd642`. The operator confirmed that no arm motor
was re-zeroed or replaced. Current right wrist feedback maps to 76.364 degrees
with the previously resolved minus-90-degree offset, within 0.110 degrees of the
recorded 76.473 degrees. Its alternative single-turn interpretation differs by
180 degrees. The other three wrist readings agree within 0.088 degrees.

`wrist_reference.py` runs the normal SDK resolver first. Only the specific right
WRIST_3 far-stop rejection can use the fallback. It requires the exact qualified
SDK version/resolver digest, hub serial, geometry identity and Linux boot ID;
the explicit unchanged-motor confirmation and source-record digest; a maximum
six-hour monotonic lifetime; correct CAN IDs and 12.5-radian encoder scales;
and three fresh, healthy holding samples of all four wrists. Each wrist must
match its recorded angle within 0.25 degrees and remain stationary within
0.10 degrees. A final fresh full-arm read must pass existing measured joint
limits. Failure or cancellation rolls the reference back to unresolved.

The reference file is deliberately **not** bundled in Git or silently created
from a prediction. It is scoped to this old stationary posture and boot. A
changed pose, motor replacement/re-zeroing, boot, SDK implementation or identity
requires new qualified evidence; never edit the file to suppress a rejection.
Native resolution still handles ordinary, unambiguous starts. Delete/invalidate
this commissioning reference before motor calibration or hardware changes.

This is an adapter-local compatibility bridge for the qualified SDK's private
offset storage, not a general SDK calibration API. Full trajectory validation,
contact checks, live tracking and configured remote-link timeout remain active.

### Table-ready tracking and stop reporting, 20 November 2026

The reported clear VR-to-Table-ready start is covered by replay tests, including
its interrupted posture. Explicit scene override v3 omits the inferred forward
ceiling and initial-gripper no-lowering rule while retaining mechanical checks.
Table-ready retiming limits both elbow target rates to 0.015 rad/s after a live
right-elbow tracking stop; other joint/tip limits and the hard 2-degree live stop
remain unchanged. Annotated Moving status (including target-surface height) now
ends on held telemetry and raises the existing error notification on a stop.
No stopped trajectory resumes automatically; a fresh explicit Move is required.

Live verification on SDK 0.2.47 completed the splayed Table-ready move from the
interrupted posture. The robot reported Target reached / Holding, maximum joint
error 0.85 degrees and no fault. FK of the measured endpoint gave a lowest elbow
surface of 0.60083 m and lowest gripper surface of 0.65830 m, above the configured
0.580 m scene minimum. These are model-derived heights in the current robot frame.

Final verification: 598 F# tests passed; 575 Python tests passed with 17 optional
runtime tests skipped. Fantomas and the benchmark consumer build passed. The
matching Release app and adapter were loaded and the physical move completed.

## Workstation trajectory preflight

Workstation-generated motion goes through the packaged robot acceptance code before upload. For a Cosmos solved-joint chunk, Windows reconstructs the 120 Hz trajectory with the same retimer that the Jetson uses. The shared checks cover joint order and bounds, grippers, velocity and acceleration, hand speed, workspace, full-arm table clearance, inter-arm separation, the braking trajectory, and successor position, velocity and acceleration. Windows evaluates the robot-exported SDK capsule and box pairs at each timed sample. The required distance includes the larger swept-motion reserve from the two adjacent intervals. Ordinary desktop plans also check the final sampled path, measurement-normalization spans where applicable, and the separate rules for moving out of an existing overlap during rest recovery.

Preview and execution use the same numerical preflight over either transport. A body rejection identifies the calibrated pair and sample. Windows tries another arm posture with extra clearance for that pair, then a shorter contiguous prefix or a bounded sequential approach when the strategy permits. Partial approaches keep the jaws held and consume zero Cosmos rows. The controller records the first planning failure alongside the accepted retarget result.

The controller build packages the shared numerical scripts and surface data. The Windows worker uses Python with NumPy from the repository environment, the configured `AXOL_SIMULATOR_PYTHON` interpreter, or Python on PATH for a standalone installation. Reconnect with the rebuilt controller to deploy the matching Jetson adapter. Solved requests and previews compare the numerical validator revision and collision profile before motion upload.

In sequential tasks the Jetson includes the preceding two measured cycle outcomes and the active progress settings. Windows checks whether a candidate would trigger the three-cycle negligible-motion or reversal guard if it tracks the proposed endpoint. A fresh observation can then supply a different approach before another unproductive command is sent. The Jetson verifies actual tracking and task progress after the hold.

The Jetson rechecks the measured start, remaining observation lifetime, active parent at the robot-clock handoff, operator authority, live tracking and safe stop. Movement, a Stop command or a missed deadline after preflight can still invalidate a candidate. The three recorded wrist-camera regressions live in `tests/Axol.Client.Tests/solved-camera-replay.json`.

### Workstation Cosmos task constraints

At task start the arm executor returns `task_constraints` in `task_begun`. The Windows service retains that acknowledgement for the run. Each QUIC or LiveKit planning request must present the same JSON values before Windows plans or submits a chunk. The Jetson checks its current settings against the acknowledged values again when issuing an offer and when accepting an upload. A changed override requires a fresh task. The accepted settings also appear in each cycle's `planning-request.json`. Standalone solved previews receive their own observation-bound settings. The exported SDK collision profile travels through the existing model handshake and is checked by profile identity. A numerical revision identifies the packaged shared validator.

| Guard in the Jetson execution path | How Windows handles it | Source |
|---|---|---|
| Run, model, observation, parent, row count, channel order, finite values, joint and jaw bounds, partial approach and held jaws | Validate the bound request and solved rows with the shared chunk parser. A partial move holds measured jaws and consumes zero policy rows. | `jetson_cartesian.py`, `native_actions.py` |
| Task workspace, table reference, gripper geometry, full-arm and finger envelopes, retarget lift and path reserve | Bind the approved task workspace, check intermediate samples and the stopped endpoint. Named-pose scene overrides apply only to the specified pose operation. | `app_motion_bridge.py`, `tip_height.py`, `task_surface_retarget.py`, `pose_scene_override.py` |
| Self-collision, inter-arm separation, camera/body pairs and motion between samples | Use the robot-exported collision shapes, pair floors and SDK calibration fixtures. Each timed sample includes the adjacent sweep allowance. | `MotionModel.fs`, `app_motion_model.py`, `sdk_collision.py`, `app_motion_bridge.py` |
| Speed, acceleration, elbow rate, tool speed, gripper ordering, path length, cycle time, braking, stationary tail, successor continuity | The solved-task retimer uses the same effective limits on both machines. The snapshot reports both requested limits and the limits after applying built-in ceilings. | `jetson_cartesian.py`, `task_trajectory.py`, `sequential_cycle.py` |
| Observation and task lifetime, start-state drift, robot-clock handoff | Check start joints and available jaws against the observation. Carry the remaining task time on each offer. Include local compute and delivery allowance for solved chunks. Jetson rechecks elapsed time and the actual parent on upload. | `task_executor.py`, `task_completion.py`, `workstation_preflight.py` |
| Endpoint tolerances and progress overrides | Use the session's effective joint tolerance and progress flags. Verify that perfect tracking of the planned endpoint could meet the clearance criterion. Predict negligible or reversing motion using recent measured cycles. | `task_completion.py`, `sequential_cycle.py` |
| Camera freshness and synchronization, measured tracking, endpoint settling, torque/contact, fresh authority, servo timing, Stop and base ownership | Jetson checks live observations before capture, upload, dispatch and during execution as applicable. Windows receives the live tracking, contact and authority settings. Only fresh robot feedback establishes the actual tracking error, contact, stable interval and motion authority. | `task_executor.py`, `arm_authority.py`, `arm_server.py`, `native_authority.py` |

The contract applies to workstation-planned Cosmos tasks. The installed SDK and firmware can stop motors on additional internal conditions. The controller has no prediction of future contacts or private firmware state. Change controller settings before starting the next run; the numerical preflight stays bound to the run it acknowledged.
