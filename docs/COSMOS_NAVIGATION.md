# Supervised Cosmos navigation

The Windows F# controller implements look → propose → approve → move briefly → stop.
Cosmos sees one frozen left-wrist RGB frame and its operator-selected target. It
returns only forward, turn-left, turn-right, stop or clarification. It does not
choose motor values, measure clearance, recognize an unknown room's identity or
execute a route. The operator confirms every step, doorway passage and arrival.

## Operator workflow

1. Connect; confirm the clear workspace; Enable Arms / Hold. Use existing joint
   controls to aim the LEFT WRIST camera forward while keeping the arms clear of
   the base footprint. Verify the live view. Capture Navigation camera pose.
2. Select that pose and click Prepare navigation / Plan only. Review the arm
   preview and explicitly Start reviewed plan. Wait for Target reached.
3. Verify the forward image and check the navigation clearance confirmation.
   Click Enter Navigation hold. This freezes arm targets and prepares the wheels
   stationary; it does not arm base movement. If preparation was interrupted,
   click Prepare navigation wheels / Stationary while stopped.
4. Enter a description of the next visible doorway. Click the LEFT WRIST live
   image. A frozen copy of the exact observation and normalized target point is
   shown beneath the live previews. Click Observe with Cosmos.
5. Review the recommendation and independently check floor clearance, doorway
   width and space around the entire robot. Check clearance for this step, then
   Start reviewed navigation step. The proposal expires five seconds after its
   camera capture; if expired, select a fresh frame and Observe again.
6. The step stops and parks. Select a NEW frame captured after completion and
   repeat; no proposal is automatically applied. Confirm doorway passage / Arrival
   stops navigation. Return to arm manipulation requires a stopped, parked base.

Stop/Space/disconnect invalidate authority. Focus changes cancel pending
observations/proposals and stop any step while retaining fixed arm hold. Explicit
Stop exits navigation; reconnect requires preparation again. Grippers and lift
are excluded. This is supervised RGB guidance, not autonomous obstacle avoidance.

## Control boundaries

Arm manipulation retains stationary-base exclusion. Navigation hold is the one
explicit exception: a robot/model-bound taught pose is verified within 2 degrees
before holding the measured joints. Arm planning/movement is blocked in this mode.
Fresh arm telemetry (100 ms), tracking (2 degrees), SDK faults and fresh left-wrist
capture (500 ms) are monitored on the robot. Capture timestamps and a camera UUID
prevent queued video or a restarted camera from granting authority.

Each typed step binds proposal UUID, base generation/epoch, arm generation, pose
UUID, camera UUID and exact frame sequence. The robot validates the observation
from its capture history (five-second expiry), consumes proposals, and accepts
only one fixed axis: normalized forward/yaw demand 0.05. Duration is capped at
0.5 seconds, checked by the 50 Hz robot loop; heartbeats cannot extend it. Existing
wheel speed ceilings and SDK watchdogs remain active. Fresh UI input is required;
150 ms without renewal stops/disarms. Stationary wheel enable is separate from
Start, so SDK startup cannot execute a step from an expired input snapshot.

Shared immutable snapshots use the existing atomic interlock transport, including
Windows shared-replacement semantics. Publication failure retains the old timestamp
and expires authority. Motor commands still use the existing single-owner WebSocket
through the SSH tunnel. Model, video and IK work do not run in the base loop.

## Validation and commissioning

Navigation tests cover mode/pose/session bindings, fixed-axis demands, hard deadline,
expired UI, stale capture, camera restart/failure, arm drift/faults, replayed commands,
Stop/reconnect and malformed model output. A three-process simulation exercises the
actual F# runtime, arm adapter and camera transport, including stationary preparation
and UI-stall stopping. Desktop tests verify approval survives rendering.

Synthetic frozen doorway/ambiguous/obscured images exercise Cosmos. These do not
replace real wrist-camera recordings or powered commissioning. Before doorway trials,
verify the physical camera pose and held-arm stability; measure isolated steps and
stopping distance on an open level floor. Demands are not metres or degrees. Keep a
spotter and approve each step. Depth, odometry, mapping and continuous navigation are
future work. No physical trial is run by the development validation scripts.


### Development validation — 2026-10-07

The complete solution passed 120 .NET tests (72 client, 45 controller, 3
kinematics); the adapter suite passed 103 tests. Fantomas checked the changed F#
files. Additional tests inject an inference timeout, a stale selected frame and
Stop/clarification responses; none produces a startable plan, and a fresh image
permits retry after inference failure.

The three-process F# integration worker exercised forward, left turn and right
turn over the actual simulated WebSockets. Each completed with a parked base and
unchanged arm joints. UI-stall stopping and consumed-proposal rejection passed.
End-to-end completion took approximately 0.54–0.56 seconds, including command and
status transport; fake-clock adapter tests independently verify the 0.5-second
robot deadline cannot be extended by pulses.

The running Cosmos3-Edge endpoint accepted the frozen synthetic image fixtures
and returned valid Stop responses for doorway, ambiguous and obscured views.
The synthetic doorway was interpreted as closed, and the obscured-view response
repeated prompt context rather than useful visual evidence. These results verify
transport/schema and stopping behavior, **not reliable visual navigation**.
Recorded real wrist-camera images and physical commissioning remain pending.

Local orchestration uses F# scripts; no validation command connects to the real
robot or enables its motors.
