# Mirrored Table ready

Table ready now mirrors the calibrated right arm onto the left in robot coordinates
(+X forward, +Y left, +Z up). The right-arm target is unchanged. Both hands have
matching forward reach and height with opposite lateral offsets and mirrored
finger directions. The same rule applies to Splay elbows and its height-selected
calibrations. The SDK hand frames mirror local X; the local -Z finger direction
is preserved under reflection across Y=0.

For SDK 0.2.37, the ordinary wrist references are approximately
(0.088783, ±0.208965, 0.692096) m and fingertip centres are
(0.229582, ±0.183843, 0.715956) m. These are modeled robot-frame coordinates,
not measured table clearances. Finger meshes are not identical between sides.

The episode 0/frame 352 recording remains unchanged. Only the derived ready-pose
calibrations changed. Planning uses fresh measured joints and validates the full
route. Longer Table-ready routes can add intermediate stops to remain within the
existing segment-duration limit. Gripper commands, limits, tracking and motion
authority are unchanged.
Use Set pose, optional Splay elbows, and Preview/Move. The shared Override
table/depth checks checkbox remains available and scoped to Set pose.

Splay selects a calibrated endpoint using the scene height even when **Override
table/depth checks** is selected. The override skips estimated surroundings on
the route; it no longer discards the endpoint-height request. The endpoint must
clear the 10 mm scene margin plus 15 mm settling/planning reserve. With a 0.570 m
scene estimate on SDK 0.2.37, the selected elbow surface is approximately 0.59985 m.
This leaves 19.85 mm above the 0.580 m live floor. Hands remain mirrored; the
higher calibration can also raise the wrists slightly.

With Splay and the scene override selected, planning now first tries the existing
height-aware route, including a non-lowering lift-first entry when the measured
gripper starts within the permitted retraction band. The original override and
exact destination remain bound to the public plan. This is a route preference,
not a claim that estimated-table enforcement is active under override; if that
route is infeasible, the existing override planner remains available. Cancellation
does not trigger a fallback. Task-start height checks are unchanged.

For the November 9 captured posture, the preferred route takes 66.0 seconds,
starting with a 1.9-second upward entry. The former override route took 168.9
seconds and dipped to 0.5565 m. The new route passes F# geometry and independent
Python acceptance; its endpoint clears the 0.595 m reserved height. This is
offline route evidence, not confirmation of physical clearance or task completion.

This fixes a task-start rejection from the lower splayed preset (measured right
elbow 0.55536 m). Tasks still require a clear measured starting posture: the
operator must explicitly move to the higher Table-ready pose before Start.
Task retargeting preserves horizontal wrist goals, orientation and jaw order,
uses at most 200 mm upward correction, and falls back to validated partial
approaches. Five offline successive approaches from the new endpoint passed the
unchanged 5 mm path reserve on the retained November 7 prediction. Replay is not
physical task completion. Matching scene-override capability version 2 is required.

---

The following sections describe the earlier calibration and retained legacy workflows.

> Current UI: see [Arms / Wheels controls](OPERATOR_CONTROLS.md). The staged
> Position robot wizard and mandatory review/clearance controls below are legacy
> protocol reference. Ready-pose targets and geometric planning rules are retained;
> current-pose Wheels mode is a separate session-bound operation.

# Default ready poses

Set pose offers VR ready and Table ready. **Splay elbows** switches Table ready to the wider posture.

- **VR ready**: left joints −9°, −5°, 0°, 18°, 0°, 0°, −9°; mirrored right arm. This keeps the SDK-style slight elbow bend with 5° outward shoulders. The stock configured/settled VR rest target failed the current SDK lift-plate clearance check; the outward adjustment passed independent installed-SDK screening.
- **Table ready**: the right gripper preserves its calibrated recorded position plus 101.6 mm of lift on SDK 0.2.37 (25.4 mm on the older model). The left arm mirrors that right-arm target, rather than preserving the asymmetric recording. Verify actual clearance before driving toward the table.
- **Table ready (splayed elbows)**: keeps the standard preset’s wrist position and orientation, with higher, wider elbows. On SDK 0.2.37 both elbow surfaces rise about 11 mm. Preview the wider sweep before moving.

Open **Set pose** from Tasks or Manual controls. The dedicated panel has **Poses**,
**Position robot**, and **Advanced** tabs. **Back** restores the original page and task draft.
Cameras and Actions remain beside the panel.

While disconnected, select **Settings → Guards → Table Ready elbow speed limit (rad/s)** to set the maximum speed for both elbows on the next session’s Table Ready plans. The default is 0.015 rad/s. The preview gives the scheduled duration for the measured start and selected destination.

On **Poses**, select **VR ready** or **Table ready**. Selection does not command the robot.
The panel shows the next required step: confirm **Away from table / At table**, confirm
supervision, explicitly **Enable hold**, then **Plan route**. For At table, inspect the
geometry summary; **Edit in Setup** and **Back to pose controls** allow correction.
Adapter support is checked automatically per session; failures offer Retry.

Review the actual route in Actions and the always-visible duration and forward/left/right/rear
swept bounds. Confirm the envelope is clear, then explicitly **Start VR ready** or
**Start Table ready**. Changes of destination are locked until the active plan is discarded
or movement stops. **Details** holds numeric joints, provenance, support checks, and diagnostics.
**Advanced** includes joint controls, Cosmos requests and diagnostics. The Cosmos endpoint and model are under **Settings → Cosmos**.

Each destination can be requested from fresh measured joints without completing the staged
positioning workflow. Panel navigation never enables or starts movement, grants clearance,
or discards a route. Closing an active panel leaves **Open controls** and its status on the
main page; reopening restores the relevant workflow. Session-only UI choices and safety
confirmations are not restored from disk.

For splayed Table ready with an explicit clear-scene override, no table geometry, and no required lift, the planner first checks a coordinated joint-space route. The elbows and shoulders can travel together. Review its forward sweep in the preview. If the route fails validation, the planner tries the staged alternatives within the same search budget.

Planning stays in the app F# library. The deterministic search uses sideways/upward
intermediates and staged joint orders, selecting the smallest fully validated forward
sweep first, then width, rear extent and duration. The forward corridor is the larger
of the measured start and target envelopes plus 20 mm; the default side/rear limits
remain 0.98 m per side and 0.88 m behind. Search is bounded at 120 seconds after
warmup, with at most eight fully retimed/validated routes. This is a bounded search,
not a guarantee of the global mathematical optimum. No route means no executable plan.

Targets, original start, scene, robot/model/session, arm epoch and base/frame epochs
are bound into each plan. Changing base epoch/session or table values requires fresh
workspace confirmation and planning. Confirmations and motion authority are never
restored from disk. Grippers are unchanged. Complete link/open-gripper geometry,
SDK collision, velocity, acceleration and tip-speed checks remain in force.
VR ready retains the SDK contact guard. Default transitions allow lowering, using a gripper height reference of 20 mm
above the model floor, or the lower start/target envelope for a low rest posture.
Full floor, link, SDK and table checks still apply. Raising
to front carry keeps its original no-lowering rules. These policies are separate.

The adapter independently checks target identity, `compact_defaults_v1`, complete
trajectory/preview geometry and scene bindings. Older adapters reject the new commands.
VR ready and a table-ready pose reached away from a confirmed table only retain arm
hold; they do not certify carry/positioning or task readiness. Table ready reached
with confirmed table geometry uses the existing task handoff checks and explicit task
Start. Remote authority stays at 500 ms; robot-local feedback and tracking limits
are unchanged. Physical enabling and every Start remain operator actions.


Numerical commissioning on 2026-11-01 passed installed-SDK validation for zero →
VR ready, VR ready → Table ready, Table ready → VR ready and the supplied
interrupted rear-fold pose → Table ready. The last route took 16.53 s to calculate,
with 151.175 s planned motion and full sweep bounds of 0.363 m forward,
0.700 m left, 0.615 m right and 0.564 m rear. These are checked examples;
new requests always use fresh measurements and need operator review/Start.
No physical movement was used for these checks.

Position robot provides manual keyboard driving after a verified folded-arm hold. **Preview arm fold** plans only arm preparation; the base stays parked until the operator explicitly enters driving mode and arms the wheels.

The tabletop-height field starts at **30 inches / 0.762 m** above the modeled floor.
This is an editable estimate. Blank or absent saved heights use it; explicit heights
are preserved. Base positioning clears the footprint and all geometry confirmation,
while retaining the height as a starting value for the next confirmation.

## Raising into the higher splayed pose

With Splay elbows selected, Table ready chooses a calibrated posture for the
configured tabletop and the normal 10 mm surface margin, plus 15 mm of settling
reserve. At the provisional 0.570 m table setting, the SDK 0.2.37 target has
elbow-envelope lows of 0.5980/0.5998 m and conservative gripper lows of
0.6083/0.6668 m. These are robot-model coordinates, not a verified floor-to-table
measurement.

If the current elbows are below the global floor, Preview can offer the existing
clearance review. A matching app and adapter may produce a one-use
raised_ready_v1 route only to that exact high splayed destination. The normal
tabletop setting is retained. Both grippers must initially clear the tabletop by
2 mm and neither elbow may start more than 40 mm below the normal floor.
Initially low surfaces cannot descend along the accepted path. Full joint,
body/cross-arm, SDK, scene and interval clearance checks still apply.

Review the actual upward sweep and use Raise to Table ready once. The review is
bound to the original posture, tabletop, scene capture, plan digest, model,
operator token and arm/base epochs. Changed or expired reviews require a new
route. Speeds stay at 0.05 rad/s and 0.01 m/s hand speed, with the SDK contact
guard and existing tracking/freshness checks. As each measured surface clears
the normal floor its full guard latches on. Arrival requires measured normal
clearance. This exception grants no task authority. A fresh explicit task Start
uses the full normal floor.

The captured-posture offline regression produces a 22.325 s upward route.
A representative guarded task approach from its endpoint also passes app and
adapter validation. This verifies numerical feasibility, not successful cup
manipulation or physical commissioning.

The read-only Jetson guard benchmark (512 samples, no motor drivers) measured
1.19 ms median, 1.42 ms p95 and 4.33 ms maximum on the connected robot. This is
the guard cost alone, not the complete control-loop duration. The existing 50 ms
local watchdog and configured remote authority budget remain unchanged.

### Combined stereo and height review

Stereo-cell conflicts and the scalar scene-height margin are evaluated separately.
When a retained Table ready start is inside the normal 10 mm margin but clears the
existing 2 mm reviewed minimum, a voxel conflict must not hide **Review clearance
override**. That one review displays the exact route and intersecting cells, keeps
the calibrated high splayed endpoint, and requires the existing explicit one-use
**Override clearance & move once** action. Reviewing alone grants no authority.
The normal scene height, recovery entry thresholds, 0.25 mm live recovery bound,
tracking/freshness/watchdog checks and gripper behavior are unchanged.

The captured November 7 start had a left finger at 0.57476 m versus a normal
0.580 m minimum. Its former stereo-only exception entered lift-first recovery and
stopped on its starting-height guard. The explicit combined 2 mm review instead
produces a complete 13.075-second route with a 0.57476 m minimum and the unchanged
high splayed destination. This is an offline replay and a simulated execution;
physical commissioning remains operator-controlled. Recovery failures now identify
the measured or next-target surface, its actual height and bound in the app and
bounded .NET logs.
The installed SDK independently accepted the captured combined-review route in a
motor-free audit: 9.81 s cold validation and 0.391 s for three warm repeats.
