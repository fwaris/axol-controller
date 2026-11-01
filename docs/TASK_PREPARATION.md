# Task preparation

Use **Tasks → Prepare for task** for the staged workflow. Connect remains read-only.
Physical enabling, each arm Start, wheel Arm and task Start remain operator actions.

1. **Check support** verifies adapter capabilities only; it does not plan or move
   the arms. After the persistent Supported result, confirm **I will supervise;
   the workspace is clear** in this section, then explicitly **Enable arms** to
   hold their measured pose. **Plan compact raise** away from the table.
   Review the actual route in Actions and its full swept bounds. Confirm the displayed
   envelope is clear, then explicitly Start. No ordinary saved-pose fallback is used.
2. After verified carry arrival, enter **Positioning hold**. Prepare the wheels
   stationary, release all keys, then Arm positioning wheels. Hold Shift with
   W/S/A/D/Q/E. Demand is capped at 0.05 (one quarter of normal manual demand).
   Space disarms. Arms remain fixed; arm/gripper/lift/navigation/task operations
   are blocked. Entering the mode cannot move the base.
3. **Stop & park** waits for a correlated Stop acknowledgement and actual parking
   before restoring arm manipulation. Old table measurements are cleared.
   In Setup, enter height and footprint in the new parked robot frame. Confirm them
   in Prepare for task; the adapter acknowledges that specific geometry.
4. **Plan training-ready unfold** generates a new measured-start, table-aware route.
   Review and confirm its envelope, then explicitly Start. The target remains
   the recorded episode 0 / frame 352 pose. Task execution needs its existing Start.

Preparation failures show a persistent, dismissible error notification, even when
another page is open or the preparation panel is scrolled. Click it to return to
Tasks. Repeated telemetry does not repeat the notification; a failed retry does.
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

The planner searches deterministic mirrored shoulder-back, shoulder-out, elbow-plane
and elbow-fold stage orders. Left-arm search seeds in degrees are:
shoulder 1 −75/−60/−45, shoulder 2 −70/−55, shoulder 3 −120/−90,
elbow 100/120/140; right values are mirrored. Carry wrist targets remain zero.
The search also tries coordinated outward/folded intermediate stages, preserving
the actual asymmetric measured inputs. Wrist changes are part of the validated
lift; attitude compensation adds small intermediate stops for zero/low starts.
Direct coordinated segments and individual-joint orders are all checked under
the same constraints. These are search seeds, not executable presets.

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
routes are fully validated; accepted routes are ranked by forward reach, total
lateral extent, rear reach and actual retimed duration. Failure returns no route.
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
Capabilities must be negotiated with matching adapters. Older adapters reject
this workflow. Preparation authority and chunk history are never persisted.

Preview geometry is bounded and sent once per plan. Telemetry carries metadata.
The retained observation host, visualization toggles, orientation, playback
controls, raw action inspection and separate camera presentation are preserved.
