> Current UI: see [Arms / Wheels controls](OPERATOR_CONTROLS.md). The staged
> Position robot wizard and mandatory review/clearance controls below are legacy
> protocol reference. Ready-pose targets and geometric planning rules are retained;
> current-pose Wheels mode is a separate session-bound operation.

# Default ready poses

Tasks and Manual controls expose two reusable destinations:

- **VR ready**: left joints −9°, −5°, 0°, 18°, 0°, 0°, −9°; mirrored right arm. This keeps the SDK-style slight elbow bend with 5° outward shoulders. The stock configured/settled VR rest target failed the current SDK lift-plate clearance check; the outward adjustment passed independent installed-SDK screening. This preset is separate from the existing SDK reset recovery action.
- **Table ready**: the unchanged recorded operating pose, episode 0/frame 352.

Open **Set pose** from Tasks or Manual controls. The dedicated panel has **Poses**,
**Position robot**, and **Advanced** tabs. **Back** restores the original page and task draft.
Cameras and Actions remain beside the panel.

On **Poses**, select **VR ready** or **Table ready**. Selection does not command the robot.
The panel shows the next required step: confirm **Away from table / At table**, confirm
supervision, explicitly **Enable hold**, then **Plan route**. For At table, inspect the
geometry summary; **Edit in Setup** and **Back to pose controls** allow correction.
Adapter support is checked automatically per session; failures offer Retry.

Review the actual route in Actions and the always-visible duration and forward/left/right/rear
swept bounds. Confirm the envelope is clear, then explicitly **Start VR ready** or
**Start Table ready**. Changes of destination are locked until the active plan is discarded
or movement stops. **Details** holds numeric joints, provenance, support checks, and diagnostics.
**Advanced** holds saved poses, joint controls, Cosmos and SDK recovery in collapsed groups.

Each destination can be requested from fresh measured joints without completing the staged
positioning workflow. Panel navigation never enables or starts movement, grants clearance,
or discards a route. Closing an active panel leaves **Open controls** and its status on the
main page; reopening restores the relevant workflow. Session-only UI choices and safety
confirmations are not restored from disk.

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
