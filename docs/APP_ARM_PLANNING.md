# App-side F# arm planning

`Axol.Motion` owns numerical planning for all arm operations: joint steps, hand translation, saved poses, optional VR reset, policy prefixes, task chunks and joins, task return, compact preparation raise and table-aware unfold. It also generates display-only action geometry. No function in this library enables motors or starts execution.

The shared libraries are immutable NuGet packages: FsIK 0.1.0-local.7 and FsMotion 0.1.0-local.4. Solver code is not linked into the controller. FsMotion provides imported capsule geometry, collision-aware routes, coordinated stage retiming and quintic task curves. Preparation candidate batches use FSharp.Control.AsyncSeq with at most eight workers, leaving two logical CPUs available where possible. Repeated prefix FK is cached within each search behind an immutable interface, with at most 8,192 admitted entries.

## Inputs and model

Each request contains the current measured 14 arm joints, the typed wire action and its task/observation/session bindings. Task actions retain the original 32 x 16 native values. Native order is seven left joints, left gripper, seven right joints, right gripper; joints use radians and grippers use 0 closed / 1 open. Task curves retain velocity, acceleration and their continuous splice clock.

The robot exports its actual arm URDF, joint order/limits, full-link and open-gripper envelopes, recorded episode 0/frame 352 training target, SDK collision capsules and active per-pair clearance floors. Hardware export includes 46 capsules and 144 active pairs, including SDK head, camera, finger, deck and virtual-base geometry absent from the older arm-only URDF. These are anchored to URDF frames and checked against 21 SDK numerical configurations before export. F# applies a 2-micrometre conservative comparison reserve. The exact canonical definition and URDF bytes have independent SHA-256 identities. Cached definitions are reauthenticated on every request.

The SDK's calibrated settled VR-reset target and reset/contact configuration remain numerical inputs. The app generates its trajectory. It preserves reset-only recovery from pre-existing modeled overlap, requires a clear endpoint and retains the SDK playback/contact guards and 30-second reset bound. A configured endpoint which fails the collision policy is refused, without changing the target or relaxing that policy. The presently configured hardware reset target fails elbow/base clearance by about 1.9 mm; the recorded training-ready target passes.

## Transport and acceptance

One retained `AppPlanningHost` belongs to each window. A separate pinned SSH connection creates a loopback reverse forward to it. The supervisor receives the ephemeral port and random token over authenticated stdin, then passes them only to the arm worker's environment. Simulation uses the same service directly over loopback. Large trajectories never travel through the timed arm websocket, base connection or Elmish model.

The protocol authenticates `AXOLMOTION1\n` followed by the 64-hex-character token. A one-byte success acknowledgement precedes frames containing a four-byte big-endian compressed length and gzip JSON. Compressed and decoded payload limits are 16 MiB and 32 MiB. A request binds its original JSON and model profile to all trajectory datasets by SHA-256. Socket closure cancels app work; preparation searches have a 120-second budget and fully retime at most eight shortlisted routes. Progress is generation/epoch-bound and throttled to 200 ms between updates to the same stage.

The robot performs final independent NumPy/SDK checks before assigning its own plan identity. This is validation, not route search. Existing session, measured-pose, base-frame, review, focus, freshness, tracking, contact and explicit Start guards remain in the robot processes. Hiding or showing visualization grants no authority. The updated app always configures app planning; an unavailable configured tunnel fails the request. The worker requires that configuration; absent configuration also fails closed. Obsolete Python route generators have been removed. Shared robot-side geometry, validation, SDK inputs and runtime sampling live in dedicated modules; see [Robot Python adapter](ROBOT_PYTHON.md).

## Validation

The numerical checker exercised every motion kind over the real reverse SSH tunnel without motor interfaces or control commands. Joint, saved-pose, translation, policy/task, return, display-only, raise and unfold plans passed independent hardware SDK acceptance. The configured VR reset was safely rejected for its endpoint clearance. The measured preparation fixture took approximately 12 seconds on the PC and 16 seconds including model transfer and independent robot acceptance; its reviewed movement duration remains approximately 170 seconds under the existing motion limits. These are fixture measurements, not latency guarantees.

Run the complete F# solution and Python adapter suites, the pinned-library suites and independent oracle, the benchmark consumer build, Fantomas and Windows UI checks. Physical commissioning remains operator-controlled.


## Passive focus changes and reviewed plans

Losing focus or selecting text suspends drive input. When the base is already
disarmed with no queued/in-flight drive authority, that does not send a redundant
wheel Stop or change its epoch. This preserves a preparation plan's stationary
base binding. Active driving, pending arming, navigation and positioning authority
are still stopped/disarmed. Explicit Stop, Escape, close and disconnect retain
their epoch-revocation behavior. Robot session, epoch and motion-frame validation
is unchanged; an actual base authority/frame change still requires a fresh plan.


## Remote execution authority and validation history

Numerical planning does not grant movement authority. Explicit arm/task Starts
bind a fresh ID to the request epoch and arm generation. The separate authenticated
`/authority` socket renews at 20 ms intervals with an absolute deadline no more
than 500 ms after the captured input. Command replies cannot block this loop.
Stop is latched even if its revocation reaches the robot before Start. See the
[authority protocol](ARM_CONTROLLER.md#independent-remote-arm-authority) for
ownership, replay rejection and the unchanged robot-local checks.

Authority-channel validation on 2026-11-01, before the Python adapter cleanup,
passed all 222 F# Release tests and 214 Python tests,
including 18 motion-library and 103 Windows UI tests. Five targeted Debug wire
tests also passed. Complete simulated motion survived 350 ms control-reply delay
and 280 ms heartbeat round-trip delay; Stop remained effective during pending
acknowledgements. Exact expiry, stale/revoked identities, queued packets,
authentication, competing channels, disconnect and task epoch transitions were
tested. Fantomas and the benchmark consumer build passed.

The updated app and all 21 adapter assets were deployed and matched by SHA-256.
Read-only reconnect confirmed preparation support and three live camera feeds.
These are transport, numerical and read-only checks; physical commissioning
remains operator-controlled.
