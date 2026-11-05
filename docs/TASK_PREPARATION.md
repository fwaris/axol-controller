> Current UI: see [Arms / Wheels controls](OPERATOR_CONTROLS.md). The staged
> Position robot wizard and mandatory review/clearance controls below are legacy
> protocol reference. Ready-pose targets and geometric planning rules are retained;
> current-pose Wheels mode is a separate session-bound operation.

# Task preparation

Use **Set pose → Position robot** from Tasks or Manual controls for the staged workflow.
Reusable **VR ready** and **Table ready** destinations are in the **Poses** tab;
see [Default ready poses](DEFAULT_POSES.md). Connect remains read-only.
Physical enabling, each arm Start, wheel Arm and task Start remain operator actions.

**Position robot is manual keyboard driving.** Preview arm fold computes a path for
raising/folding the arms; it does not plan a base route or move the wheels. After
reviewed folding and verified hold, explicitly prepare and arm the wheels. The driving
controls remain visible before that point with a short explanation of the lock. Use
Shift + W/S for forward/back, A/D for sideways motion, and Q/E for turning. Release to
stop; Space disarms; Stop & park completes positioning. The visible Position robot tab
accepts these keys whether opened from Tasks or Manual controls; leaving it stops input.

1. Adapter support is checked automatically. Confirm the clear workspace and explicitly
   **Enable hold**, then **Preview arm fold** away from the table.
   Review the actual route in Actions and its full swept bounds. Confirm the displayed
   envelope is clear, then explicitly **Start folding arms**. No ordinary saved-pose fallback is used.
2. After verified carry arrival, choose **Enable manual driving mode**. Prepare the wheels
   stationary, release all keys, then Arm positioning wheels. Hold Shift with
   W/S/A/D/Q/E. Demand is capped at 0.05 (one quarter of normal manual demand).
   Space disarms. Arms remain fixed; arm/gripper/lift/navigation/task operations
   are blocked. Entering the mode cannot move the base.
3. **Stop & park** waits for a correlated Stop acknowledgement and actual parking
   before restoring arm manipulation. The old table footprint and geometry confirmation are cleared.
   Setup starts tabletop height at **30 inches (0.762 m)** as an editable estimate.
   An entered height is preserved; blank/older settings use this default. Review the
   height and enter a fresh footprint in the new parked robot frame. Confirm both
   in the Position robot tab; the adapter acknowledges that specific geometry.
4. **Preview move to Table ready** generates a new measured-start, table-aware route.
   Review and confirm its envelope, then explicitly Start. The target remains
   the recorded episode 0 / frame 352 pose. Task execution needs its existing Start.

Preparation failures show a persistent, dismissible error notification, even when
another page is open or the preparation panel is scrolled. Click it to return to
the relevant pose controls. Repeated telemetry does not repeat the notification; a failed retry does.
A rejected route leaves the arms holding with no accepted trajectory. **Reset
preparation · retain hold** clears that failed session; it does not start movement.

## Planning location

The app's `src/Axol.Motion` F# library searches and retimes all preparation routes.
It uses pinned FsIK/FsMotion packages, the measured 14-joint start, imported URDF
and calibrated SDK collision profile, full-link/open-gripper envelopes, corridor
limits and, for unfolding, the newly confirmed table geometry. Candidate batches
use up to eight workers, leaving two logical CPUs available where possible.
The robot performs independent final validation and executes only the explicitly
reviewed plan. See [App-side F# arm planning](APP_ARM_PLANNING.md).

## Geometry and timing

The versioned `forward_fold_v1` policy defines front as robot-root +X, left as
+Y and up as +Z. At carry arrival the complete conservative open-gripper envelope
must be at least 20 mm ahead of the frontmost stationary `base`/`s1` geometry.
Both finger directions (local gripper −Z) must lie within 45° of +X, and each
`w0` wrist reference must be at least 20 mm ahead of its `e2` elbow reference.
Each open hand stays on its own side of the root centre plane. Elbows may remain
beside or behind the torso. The final operating pose remains episode 0/frame 352;
front carry is a separate raised posture for positioning.

Left-arm endpoint seeds in degrees are shoulder 1 −75/−60/−45/−30/0,
shoulder 2 −70/−55/−40/−25, shoulder 3 −90/−60/−30/0/30/60/90,
elbow 100/120/140, wrists zero. Right seeds are mirrored. The app filters these
using the endpoint policy; they are never directly executable presets. The robot
independently checks the geometric policy, without reproducing candidate search.
Coordinated intermediate stages steer toward the selected forward target planes,
preserving asymmetric measured inputs and validated wrist attitude compensation.
The endpoint-facing requirements apply to completed carry, not every intermediate
sample; a measured rear-facing start still needs a newly validated forward route.

If no initial joint-stage lift validates, the search offers a Cartesian lift
computed independently from each arm's measured pose. It holds the gripper's
world attitude and forward coordinate while moving outward during the first
40 mm of lift, then upward to candidate heights of 40/80/120 mm. Deterministic
outward/upward ratios of 1–6 search the confirmed side space. The bounded inverse
kinematics solver uses the actual joint-origin transforms and a legal elbow-fold
seed at straight-arm singularities. Small initial waypoints avoid interpolated
attitude dips. These remain numerical candidates: the full open-gripper envelope,
body collision checks, retiming, and every retimed sample must all pass before
there is a reviewable plan. The one-micrometre no-lowering check is unchanged.

Carry tips must reach 0.67 m, elbows 0.65 m. Raising cannot lower a tip below its
measured starting height. Limits are the starting/target forward envelope plus
20 mm, 0.98 m each side, and 0.88 m rear. Clearance is checked throughout the
complete retimed 120 Hz path using conservative SDK-mesh bounds, a fully-open jaw
envelope, continuous cross-arm distances and SDK collision validation. No jaw
position changes are requested. Unfolding also checks the newly confirmed table.

Readings within the existing 0.2-degree encoder-boundary allowance are normalized
to SDK command limits. Both representations and their uncertainty span undergo
geometry and SDK checks. Height references use the lower endpoints of that
explicit measurement interval, with the existing one-micrometre comparison;
executable points still obey strict commanded joint limits. The review notice
shows any correction, and the preview retains the original measured start.

Dense preliminary samples cover both ends of every segment. Complete retimed
validation additionally prevents the full open-gripper envelope from dipping
below its initial height reference during raising. Up to three intermediate
lift/fold levels are searched, with fresh table checks during unfolding.
Unfolding also keeps the entire gripper envelope at least 20 mm above the
modeled base support plane; other moving arm links also stay above that floor.
A table-aware route cannot detour through the floor.
Failure messages identify blocking links, the separation/limit and sample.
The exact supplied fourteen-joint pose is retained as a regression fixture.

Numerical warmup precedes a 120-second search budget. At most eight shortlisted
routes are fully validated. Preliminary routes are processed in bounded,
deterministic batches so a large search cannot discard already validated work.
Among accepted routes within 50 mm of the smallest validated forward sweep,
prefer narrower width, smaller rear extent, then actual retimed duration.
Failure returns no route and never substitutes the obsolete rear-fold target.
The existing 0.1 rad/s, 0.2 rad/s² and 0.02 m/s tip limits remain. Each segment
retains the existing 150-second bound; the preparation sequence is capped at
600 seconds including execution waits. Intermediate waypoints hold for at least
200 ms and require measured tracking within 2° before advancing.

## Authority and freshness

Raise and unfold use a 500 ms remote arm-authority deadline, renewed every 20 ms
on an independent authenticated channel. Pending Start/status replies cannot
block these renewals. Time in transit counts; expired packets cannot resume a
stopped plan. The local 50 ms servo-gap, 100 ms arm-feedback and 2° tracking
checks, SDK 150 ms watchdog, collision limits and explicit Start remain unchanged.
See [the authority protocol](ARM_CONTROLLER.md#independent-remote-arm-authority).

Positioning uses distinct prepare/arm/sample messages, not ordinary manual driving.
Bindings include a random token, robot model, arm session generation and epoch,
the exact held-pose digest and the reviewed carry plan ID. Base commands retain
their generation, epoch and sequence checks. Samples have an absolute deadline
and the 500 ms manual input watchdog. Independently, local arm feedback must be
at most 100 ms old and tracking at most 2°. Releasing a previously held deadman,
stale input/feedback, focus loss, changed bindings, faults or disconnects stop and
disarm the base without resuming. Recovery requires explicit preparation/arming.

A base movement revision distinguishes movement from stationary Stop commands.
Table confirmation is bound to the parked robot frame; changes invalidate it.
The exact fresh base epoch and table identity bind each unfold plan and Start.
The recorded ready pose and parked frame are checked again at task handoff.
Capabilities, requests, accepted plans and positioning bindings carry the forward-fold
policy identifier. Missing or incompatible versions reject preparation and base
arming. Arrival and positioning entry independently verify the fresh measured
posture; failure retains hold and reports the blocking requirement. Older
adapters cannot silently substitute the old carry policy. Preparation authority and chunk history are never persisted.

Preview geometry is bounded and sent once per plan. Telemetry carries metadata.
The retained observation host, visualization toggles, orientation, playback
controls, raw action inspection and separate camera presentation are preserved.

The preview retains the viewing angle, shows a robot-fixed **Front (+X)** arrow,
finger-direction arrowheads, and a faint target outline. Review also reports
target hand forward distances/heights and the full planned swept envelope.
The full envelope can extend beyond the endpoint; confirm that envelope before Start.

Dragging/resizing Axol on Windows refreshes arm-authority captures from the native
UI message loop. This does not grant background authority or increase freshness
limits. Wheel input is cleared on entry; Escape/Space still stop. A blocked UI
expires its input snapshot within the configured remote budget (500 ms by
default). Input age and delivery share that interval from capture, so retransmission
cannot extend it. New Start still requires a focused snapshot within 100 ms. Stop diagnostics distinguish UI staleness, explicit revocation and actual
remote input expiry.

## Forward-fold validation notes

The installed SDK accepted a numerical route from the supplied interrupted
rear-fold measurements on 2026-11-01. Its target fingertips were about 0.354 m
forward, 0.435 m to each side and 0.733 m high. The complete sweep was 0.402 m
forward, 0.618 m each side and 0.670 m rear, with 191.45 s planned duration.
These are a checked example, not a preset or permission to execute: new planning
uses fresh measurements and the displayed full envelope still needs review.

Complete zero and asymmetric routes also passed the frozen hardware profile.
The historical recorded low baseline passes the simulation geometry, but the
frozen SDK profile rejects that initial posture at `left_e1/lift_plate`:
20.609 mm separation versus the existing 22.197 mm requirement. That collision
check is unchanged; an invalid starting posture does not get a fallback route.
The recorded operating target (episode 0/frame 352) is unchanged.
