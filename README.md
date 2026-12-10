# Axol controller

[Direct F# policy benchmark, 2026-11-02](docs/POLICY_LATENCY.md): 1.352 s warm mean / 1.468 s p95 including F# image preparation and direct vLLM HTTP on RTX 5090 Laptop GPU.

Current policy serving: [direct F# → vLLM](docs/POLICY_SERVING.md) on port 8009; the Python gateway on 8011 is retired.

Cartesian policy: [FK labels, local training and rollout status](docs/CARTESIAN_POLICY.md). Matching builds support One chunk and Continuous; the joint policy remains available for rollback. Bulk data and checkpoints stay on D:, outside OneDrive.

Cartesian execution defaults to [Observe → Move → Hold](docs/SEQUENTIAL_TASKS.md): fresh held observations, one prediction, at most eight seconds and 30 mm hand travel, then measured verification. Continuous repeats these sequential cycles; streamed handoffs remain experimental. Bounded cycle evidence is stored at `D:\s\diagnostics\axol-cycles`. Movement is not proof of task accomplishment; cup transfer remains operator-confirmed.

Planning reliability: [startup, transfer budgets and timing diagnostics](docs/CONTINUOUS_INFERENCE.md#desktop-planning-startup-and-transfer-timing). Continuous Cartesian planning uses a bounded solved prefix; validation, stopping reserve and the configured remote authority deadline remain enforced.

Current operation: [Arms / Wheels controls](docs/OPERATOR_CONTROLS.md). Preview is optional, Move/Start authorizes motion, and the table model is optional under Setup → Advanced. Older reviewed-workflow sections below describe retained legacy interfaces.

Live transport: [local LiveKit with an encoded H.265 receive bridge](docs/LIVEKIT_TRANSPORT.md), selectable in Setup while disconnected. Video, control, telemetry, heartbeats and planning use WebRTC over Tailscale; SSH retains deployment, bootstrap and shutdown. The previous SSH transport remains available for rollback.


F#/.NET 11 Windows robot controls built with Avalonia.FuncUI/Elmish. Use **Arms / Wheels / Setup**, optional Preview, and explicit Move/Start. Tasks support **One chunk / Continuous**. Continuous defaults to Stop / time limit; automatic goal detection is available in Advanced settings. Overlong predictions use a short validated prefix, with fresh observations between continuous moves. See [current operator controls](docs/OPERATOR_CONTROLS.md) for operation and the optional table model.

```text
Avalonia UI -> F# runtime -> LiveKit/WebRTC over Tailscale
                               -> Python adapter on Axol -> Jelly SDK -> Rust/CAN
```

## Build and run

The active checkout is `D:\s\repos\axol-controller`, outside OneDrive. Use this folder for source, builds, tests and the running app. Credentials, settings and saved poses continue to use Windows Credential Manager and LocalAppData.

Use the **Connection mode** switch while disconnected: **Real Axol** connects over SSH with your saved settings; **Simulation** starts local test processes and shows moving green squares as camera test images. Changing modes clears previous telemetry and arm proposals. It does not connect or enable motors; press **Connect**, then explicitly arm or enable joints as needed. Disconnect before switching modes.

Local simulation requires `.venv/Scripts/python.exe` with `robot/requirements-simulator.txt` installed, or an interpreter supplied through `AXOL_SIMULATOR_PYTHON`. The existing `-Simulation` launcher remains supported.

With `AXOL_MODE=simulation` and no `AXOL_ENDPOINT`, Connect starts and owns the local base, arm and camera simulator services. Supply `AXOL_ENDPOINT` only when connecting to an already running external simulator.

Requires the .NET 11 SDK (`global.json` pins 11.0.100, allowing newer patches) and Tailscale. The Windows app uses SSH.NET; no terminal or local Python is required for a normal robot connection. Windows OpenSSH is used only for manual recovery.

```powershell
cd 'D:\s\repos\axol-controller'
dotnet build Axol.slnx -c Release
.\scripts\Start-Controller.ps1
```

Open **Setup**, enter the Tailscale host (`axol`), existing Linux **User ID**, and **SSH password**. Leave **Use SSH password for sudo** checked when both passwords are the same; otherwise enter the separate sudo password. **Save settings** saves preferences and, when Remember is checked, stores the passwords in Windows Credential Manager under a host/user-specific target. `%LOCALAPPDATA%\Axol.Controller\settings.json` contains no passwords. Unchecking Remember and saving removes the saved credential for that host/user; the password stays available only for this app session.

Click **Connect**. On first connection, the app refuses authentication until you verify and explicitly trust the displayed SHA256 SSH host fingerprint. A changed host key is also refused. You can verify the matching key on Axol with `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub -E sha256` (or the matching host key file if another algorithm was selected). Then click **Trust this SSH host**, followed by **Connect** again.

Connection, task and service feedback also appears in Avalonia notifications at the top right, visible across all tabs. Up to three recent notifications are displayed. Errors and warnings do not time out; click a notification to open its relevant page. Starting or completing a connection clears earlier notifications. Connection errors remain selectable in **Setup**, with **Copy errors** for sharing the complete details. Routine success and information notifications expire automatically.

The app signs in, deploys bundled adapters and model resources to `~/.local/share/axol-controller`, establishes separate loopback SSH forwards, authenticates sudo through the SSH command's stdin, and starts the supervised session. Passwords are never passed in command-line arguments or environment variables. The supervisor discovers the installed SDK interpreter, checks watchdogs, Rust binary and existing settings, and refuses active operations or lockouts. It does not install or upgrade robot packages. **Connected · Disarmed** means the actual adapter handshake succeeded; connecting enables no motors. Real mode rejects simulator handshakes.

Deployment verifies the installed files' SHA256 hashes on Axol and uploads only changed or incomplete files. Uploads use unique temporary names; the installed bundle is not replaced until every staged upload verifies, then each file is atomically renamed into place. A cancelled transfer therefore cannot truncate the installed planner. A first upload over a relayed Tailscale connection can take longer: deployment has its own five-minute budget and file progress, followed by the unchanged 60-second robot-startup and six-second live-handshake budgets. Motor freshness/watchdog limits are not extended. No binary is executed merely to verify or deploy it.

If discovery cannot locate the existing installation, supply its paths:

```powershell
.\scripts\Start-Controller.ps1 -Username YOUR_USERNAME -SdkPython /absolute/sdk/environment/bin/python -AlmondHome /absolute/almond/settings/directory
```

Close other robot-control clients before connecting. End an older manual launcher with Ctrl+C before using the app's managed connection. The supervisor refuses active operations, lockouts, competing manual sessions and independent Rust controllers. Idle hardware connections in the browser can stay connected: their diagnostic proxies must belong to `axol.service`, which is stopped after a fresh idle check. Startup verifies that every Rust controller has exited before claiming the buses. **The browser host connection is unavailable during this exclusive session.** Click **Disconnect** or close the app to stop/disarm, end the adapter, and restore the service if it was previously running. Wait for shutdown/restoration to finish before reconnecting through the browser.

Cancelling Connect stops startup; the supervisor requires an explicit authenticated start handshake before changing service ownership. EOF or Stop on its control stream requests adapter shutdown, including when the desktop process disappears. If SSH loss prevents confirming shutdown, the app reports that restoration is unconfirmed; verify that the adapter has exited before manual recovery. It never blindly restarts a service while a Jelly controller is alive.

After an interrupted supervisor, inspect the robot and use:

```powershell
.\scripts\Start-Controller.ps1 -Username YOUR_USERNAME -RestoreAfterCrash
```

Recovery requires the inherited session lock to be free and no Jelly Rust controller to remain. It restores a service only when the saved session says that service was previously active. Independent SDK processes do not share this application's lock; the startup checks do not fence other programs launched later.

Recovery does not require an E-Stop or power cycle. Fan noise is not a session indicator: Jetson performance and cooling settings can remain active while no operation is running. Use operation status and process ownership to diagnose a blocked connection; do not disable cooling or blindly delete the interrupted-session record.

Control acknowledgements have separate transport deadlines: 3 s for stationary/disarmed commands, 1 s for armed base replies, and 750 ms for arm movement/Start replies. Read-only arm status replies use 3 s even during movement; independent heartbeats still enforce the configured motion budget. These reply deadlines do not renew motion authority. Manual wheels stop/disarm after 500 ms without fresh input (navigation retains 150 ms). Arms use a separate authenticated heartbeat channel with a 500 ms input-to-robot authority deadline; the local servo, feedback and SDK watchdogs remain unchanged. A bounded sender keeps fresh inputs flowing independently of reply latency. Shutdown sends the arm service one termination request and waits for verified cleanup; a failed arm exit or remaining core still blocks service restoration.

## Python adapter responsibilities

Python remains the robot-side SDK, execution and independent validation boundary.
All numerical motion planning runs in the app. Obsolete Python route generators
and the deployed legacy ARM64 planner binary have been removed; shared model,
geometry, validation and playback helpers are separate modules. See
[Robot Python adapter](docs/ROBOT_PYTHON.md) for the module map and testing contract.

## Choosing task and motion guard thresholds

Open **Settings → Guards → Task and motion thresholds** while the task is stopped. The controller saves edits and sends the selection with the next task. A controller using custom thresholds requires an adapter that advertises support for them.

| Where the check applies | Selectable limits |
|---|---|
| Task observation and start | Live camera age, exposure skew, snapshot transfer age, camera-to-joint alignment, observation lifetime, measured joint and jaw drift |
| Workstation-solved joint chunks | Additional clearance above the SDK body and cross-arm swept-path floors |
| Observe → Move → Hold | Duration including the validated stop, hand travel per cycle, endpoint jaw error, endpoint clearance reserve, continuous in-tolerance feedback time, progress window, minimum measured response and consecutive rejected plans |
| Endpoint and motion controls under Guards | Maximum hand position error (3 or 4 mm), maximum endpoint angular error, live tracking tolerance, Table Ready elbow speed, joint speed, acceleration and hand speed. The backend dialog shows the controls for each planning mode. |

A cycle can satisfy its hand-position limit and still fail its angular, jaw, clearance or settling-time check. The default hand-position setting for updated controllers is 4 mm. Older requests without a position selection use 3 mm. Both require fresh feedback throughout the settling interval.

The read-only list identifies who enforces the robot interlocks and protocol checks. Hardware faults, contact protection, released-arm restrictions, exclusive control, physical joint limits, watchdogs, plan identity and validated stopping remain mandatory. The extra swept clearance selector can only increase the minimum. The transport authority timeout applies on reconnect.

## Remote arm authority

Arms and Wheels share the **Movement authority timeout** in **Setup → Guards**:
100–2,000 ms, default **500 ms**. The choice is saved automatically and applies
on reconnect, so both adapters use the same session-bound budget. Higher values
tolerate longer delivery gaps and also permit a longer interval before stopping
after link loss. Eligible arm control requests carry renewals of the current movement lease. A
20 ms service timer sends fallback renewals on the authenticated `/authority`
channel when control acknowledgements stall. Ongoing arm input age and network
delivery share one budget from capture, including while dragging/resizing the
window. Repeated heartbeats cannot extend an old input sample. Robot checks
independently enforce input age plus remaining lease time within that budget;
delayed or expired packets cannot restart motion. Stop/focus revocation remains
latched until a new explicit Start. Update both app and adapter: older versions
cannot silently fall back to the previous heartbeat path.

The remote budget is separate from the robot-local checks:

| Check | Limit |
| --- | --- |
| Remote arm/wheel authority, from captured input | Configured 100–2,000 ms; default 500 ms |
| Focused UI capture age for a new explicit Start | 100 ms |
| Ongoing arm UI input age + remaining authority time | Same configured remote budget |
| Robot servo-loop gap | 50 ms |
| Robot measured-arm feedback age | 100 ms |
| SDK motor watchdog, fed by the local servo | 150 ms |
| Arm tracking error | 2° |

Local collision, joint, speed, acceleration, contact and base interlocks are
unchanged. Reconnect starts read-only. After an interruption, create and review a
fresh plan before starting. See [the arm authority protocol](docs/ARM_CONTROLLER.md#independent-remote-arm-authority).

## Driving

Connecting enables no motors. Release all keys and click **Arm** to enable stationary wheels. Hold **Shift**, then use **W/S** for forward/backward, **A/D** for left/right strafe, and **Q/E** for counterclockwise/clockwise turning. Opposite directions cancel; diagonals retain the translation limit.

Release movement keys to request zero. **Space** or **Stop / Disarm** revokes movement authority. Window deactivation, minimization, text entry, stale UI input, and lost connections stop/disarm. Reconnect does not resume motion. Explicit rearming is required.

Initial settings: wheel max 5 rad/s, translation magnitude <=0.2 normalized, yaw <=0.2 normalized, turn scale 0.5. Existing parking gains and slew are retained; axis snap and yaw hold are disabled for first calibration. Lift is disabled; arm control requires a separate explicit Enable Arms action. Requests are **normalized demands**, not m/s or rad/s body motion, odometry, or verified position. The displayed parking/fault flags are SDK reports.

The UI captures input every 20 ms. The F# worker sends only fresh captures (100 ms maximum age), keeps at most 32 requests in flight with expiring input deadlines, and uses a 1 s armed-base reply timeout (3 s while disarmed). The adapter independently expires manual wheel motion after 500 ms (navigation after 150 ms), checks expiry before renewing, and invalidates old arm epochs. Its loop runs at 50 Hz, with SDK command timeout 200 ms and CAN timeout 200 ms. Zero commands use the configured slew; these timeouts are not a guaranteed physical stopping distance. Stop/disarm retains parking hold; adapter shutdown disables wheels.

## Camera previews

Visual base/arm telemetry is sampled together at 10 Hz while keyboard and movement authority captures continue every 20 ms. Arm inputs keep stable control identities as telemetry, faults, and plans appear or disappear. Settings edits use individual typed Elmish messages; rendering a different field cannot replay a callback with an old settings record. Repeated Stop requests retain arm holding torque and invalidate movement plans. SDK startup refusals preserve the robot's reported error. Read-only telemetry shows measured joint angles and model-limit warnings without granting authority. Enable/Hold allows measured positions up to 0.2° beyond a model limit, with a fresh pose check immediately before SDK enable. This application allowance covers the observed −0.030° elbow reading; it is not a manufacturer-specified tolerance. Planning also accepts this bounded encoder allowance for the measured start and captured saved poses, projecting boundary readings to the nearest legal angle and listing each adjustment for review. All generated starts, targets, and trajectories retain the model limits; explicit Start is still required. SDK target clamping and latched faults remain in force; enabling may make a small correction at the limit.

Connect automatically opens previews for **Head / downward stereo**, **Left wrist**, and **Right wrist**, using the serial assignments and streaming preferences already saved on Axol. No VR session is needed. Cameras do not arm wheels. The head preview shows one stereo eye (left by default, or right if selected in Axol's settings); depth and model inference are not started.

Remote previews are JPEG, capped at 320 pixels wide, quality 40 and 5 frames per second per camera. Simulation uses 480×300 test images. Status shows opening, live, disabled, unassigned, stale, or a camera fault. Images clear after about 900 ms without a fresh received frame. These previews support supervised manual driving; they do not provide autonomous navigation.

SSH handshakes and camera warmup finish before the control connection starts. Video uses its own SSH connection and loopback WebSocket on the control port plus one: normally Windows `127.0.0.1:8767` forwards to Axol `127.0.0.1:8767`. Wheels remain on 8766, arms on 8768 through a third SSH connection. Endpoints stay private to loopback with camera/arm session tokens. Reserve all three ports; ports above 65533 cannot provide the full arm session.

Each physical camera captures in a separate process using the installed SDK, and the video server retains only its latest frame. The F# client uses a bounded request pipeline, coalesces frames per camera, and decodes outside the UI thread. Camera status uses DU states and Elmish messages; image presentation bypasses Elmish. Camera failure leaves the motion runtime independent. Disconnect stops the camera workers before restoring Axol's previous service. The ZED daemon and SDK installation are untouched.

An independent decoder continuously samples the latest-frame cache, with one pending decoded pixel buffer per camera. It keeps running while the UI is busy, reuses pooled working buffers, and never posts individual frames to the UI dispatcher or Elmish. The UI first presents the newest decoded pixels in one reusable `WriteableBitmap` per camera, then evaluates freshness; it invalidates painting only. `Image.Source` stays unchanged between frames of the same size. Only camera health changes enter Elmish. Cameras and the motion canvas retain their visual parents when resizing or switching compact views; those changes alter visibility and layout. Regression checks verify changing pixels with stable sources during resizing, view switching, and an intentional UI stall longer than the stale-image timeout.

The video client keeps at most three requests in flight, replenishing one after each reply. This shares network latency across the camera feeds without accumulating an unbounded frame queue. The latest-frame cache and decode stage remain bounded; stale images are still cleared at the existing freshness limit. Older camera adapters remain compatible with the unchanged version-one protocol.

Real Axol validation on 2026-10-29 recorded 1,314 displayed frames across the three feeds in 90 seconds (about 4.9 fps per camera), with no blank transitions, image-source replacements or visual detachments. Before the transport/presentation correction, the same setup recorded 90 frame updates and 76 blank transitions in 30 seconds. Local regression checks also pause the UI for 1.1 seconds while capture/decoding continues, then verify fresh pixels appear without blanking. These measurements retain the configured 5 fps limit and existing freshness checks.

Hardware check on the installed SDK 0.2.16: all three configured cameras produced fresh 480×300 JPEGs through the SSH video connection during a 20-second sustained check with wheels disabled; disconnect restored the prior service. Automated tests cover camera authentication, competing viewers, reconnect generations, bounded packets/latest frames, rendered images, and clearing images on video loss. Motion direction and stopping-distance acceptance still require supervised hardware trials.

## Development simulation and tests

All arm motion paths are planned in the Windows app's retained F# `Axol.Motion`
service, using pinned FsIK `0.1.0-local.7` and FsMotion `0.1.0-local.4` packages.
This covers manual joints/hands, saved poses and reset, policy/task trajectories,
task joins/return, preparation raise/unfold and display-only geometry. Preparation
candidate batches use up to eight parallel workers. The app imports the actual
URDF and calibrated SDK collision profile; the robot independently validates the
complete trajectory before review and explicit Start. Required joint, geometry,
freshness, identity, speed, acceleration, tip-speed and contact guards remain.
See [App-side F# arm planning](docs/APP_ARM_PLANNING.md) for inputs, transport,
model validation, measured timings and the blocked SDK VR-reset endpoint.

Task preparation now raises into **forward-fold carry**: complete open hands ahead of the torso, fingers facing robot-front +X, and a narrower fold within 50 mm of the smallest validated forward sweep. Position the base, park, confirm fresh table geometry, then review the separate route to the unchanged recorded operating pose. Matching app/adapter support is required. See [Task preparation](docs/TASK_PREPARATION.md).

Each window retains one authenticated planning host and bounded immutable-model
cache. Requests use a separate reverse SSH channel; high-rate camera presentation
and animation stay outside Elmish. Planning progress is generation/epoch-bound.
Cancellation, timeout, invalid replies or disconnect discard pending work;
reconnect reads measured joints and never resumes an old movement. Real and
simulated sessions use the same numerical service. Physical enabling and Start
remain explicit operator actions.

The desktop Simulation session sends measured arm joints over a one-way,
nonblocking loopback UDP feed on port 8003. Start the read-only 3D viewer with
`dotnet fsi scripts/Start-SimulationViewer.fsx` and open `http://127.0.0.1:8002`.
The launcher accepts `--python` for an environment containing `viser` and
`yourdfpy`, and `--urdf` for the official Axol URDF with its mesh assets.
Its defaults use the existing simulator environment/assets under
`temp/mathnet-ik/Simulation`. The viewer follows measured joints from reviewed
plans only after explicit Start; it cannot send motor commands.
Missing telemetry is labeled stale after 500 ms and retains the last pose.
This is kinematic visualization, without physical dynamics or room collisions.
Only one Simulation session should feed the viewer at a time; competing fresh
generations and reordered packets are ignored. Viewer loss never affects control.

Python 3.12+ is needed only for the simulator and adapter tests on a development PC. Hardware mode reuses Axol's installed SDK and `websockets` dependency.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r robot\requirements-tests.txt
.\scripts\Start-Controller.ps1 -Simulation
dotnet test Axol.slnx -c Debug
dotnet test Axol.slnx -c Release
.\.venv\Scripts\python.exe -m unittest discover -s robot\tests -v
dotnet tool restore
dotnet fantomas --check src
dotnet fantomas --check tests
dotnet build benchmarks/Axol.Ik.Benchmarks/Axol.Ik.Benchmarks.fsproj -c Release
```

Client integration tests start isolated simulators and an SSH test server on ephemeral loopback ports. Set `AXOL_TEST_PYTHON` to use another interpreter with the test dependencies installed. These fixtures never import the Axol SDK or access hardware. The simulator launcher explicitly selects SIMULATION mode, displayed before Connect.

Run both Debug and Release suites: VS Code Solution Explorer uses Debug by default, and its connection handshakes must work with unoptimized F# task continuations as well as Release code.

Latest validation (2026-11-01): all 222 Release F# tests and 213 Python tests
passed after the Python adapter cleanup. The F# suite includes 103 Windows UI
tests. Fantomas, Python syntax checks, the benchmark consumer build, and the
simulation launcher's syntax check passed. Execution-state-machine and retained
validation logic were compared with the pre-cleanup baseline. See
[Robot Python adapter](docs/ROBOT_PYTHON.md) for the module boundaries and retained
acceptance restriction on moving-start task joins.

## Hardware acceptance and later work

Hardware validation is required on the installed robot before relying on motion behavior: confirm settings/CAN mapping, wheel signs with short low-speed forward/strafe/turn trials, parking, key release, Stop, focus loss, SSH loss, adapter/process termination, and measured stopping distances. Use a clear level area with secured arms and a human operator. Initial development and automated tests do not constitute a hardware validation.

Cosmos3 Edge can now propose bounded arm pose actions. See [the arm operator guide](docs/ARM_CONTROLLER.md) for Enable Arms, Cosmos settings, plan review, and explicit Start. Stop retains arm holding torque; wheel driving is locked while arm mode is active. Supervised navigation hold is documented in [COSMOS_NAVIGATION.md](docs/COSMOS_NAVIGATION.md). Autonomous navigation and object-aware lifting remain future work.

## Layout

- `src/Axol.Motion`: app-side numerical planning, authenticated planning host, imported robot/collision model, preparation and task trajectories; consumes FsIK/FsMotion packages.
- `src/Axol.Client`: immutable input/domain model, versioned protocol, independent arm authority channel, transport runtime, DU/message-driven connection lifecycle, SSH transport and credential boundary.
- `src/Axol.Controller`: pure Elmish model/update, effect interpreter, Settings UI, keyboard/focus handling, desktop lifecycle.
- `robot`: Linux SDK adapter, service/session supervisor, simulator, adapter tests.
- `scripts`: manual launcher.
- `tests`: domain, UI-policy, and F#-to-Python integration tests.

SDK behavior was inspected against [Almond's public Axol source](https://github.com/almond-bot/axol) at revision `823cc3b5a6f0e64c733ecf815e8178c917c389ae` and the [Axol documentation](https://docs.almond.bot/). The installed robot is checked separately at startup.


## FsIK package

IK geometry, bounded solving and trajectory timing are maintained in the standalone `D:\s\repos\FsIK` repository. The controller's `Axol.Motion` service, Kinematics integration tests and benchmarks consume the local `FsIK` NuGet package. `Axol.MathNetPlanner` remains a legacy/offline JSON worker. Its namespace is `FsIK`. The library derives from the allocation campaign champion and exposes immutable records, DUs and lists. The pinned `0.1.0-local.7` package includes double-precision geometry and reusable solver/trajectory scratch, plus bounded local IK for hand translations. Each accepted waypoint limits absolute joint change to 0.1 rad; failed local intervals are subdivided without global restart seeds. Exhausted limits reject the complete plan. See `D:\s\repos\FsIK\docs\PATH_CONTINUITY_RESULTS.md` for correctness, allocation and timing results.

The FsIK and FsMotion versions are pinned in `Directory.Packages.props`. `NuGet.Config` maps both packages to `../../repos/FsIK/artifacts/packages` (the sibling `D:\s\repos\FsIK` checkout); other dependencies use nuget.org. A fresh machine needs both pinned packages in that feed. When they do not yet exist, build them from the corresponding shared-library revision before restoring the controller:

```text
dotnet fsi D:\s\repos\FsIK\scripts\Build.fsx pack
dotnet pack D:\s\repos\FsIK\src\FsMotion\FsMotion.fsproj -c Release -o D:\s\repos\FsIK\artifacts\packages

dotnet restore Axol.slnx
dotnet test Axol.slnx -c Release
```

Package versions are immutable; do not overwrite an existing local package. For subsequent solver changes, bump `FsIKVersion` in the library, build and validate the new package, then update the controller's pinned `FsIKPackageVersion`. The app and numerical integration host consume the pinned packages directly; no legacy Linux planner binary is deployed. Package validation uses the frozen 1,100 known-reachable target corpus and independent NumPy oracle; see the FsIK README. `src/Axol.Kinematics` is no longer a controller source project. Robot JSON protocol, model identity, plan review and explicit Start remain controller responsibilities.


## Offline collision planning and coordinated box demo

The sibling [FsIK repository](https://github.com/fwaris/FsIK) contains the standalone
FsMotion collision-planning component (`0.1.0-local.4`). It plans bounded joint-space
routes with calibrated capsule collision checks, swept-edge validation and shared
trajectory timing. The app uses it for hardware plans subject to independent robot
validation, operator review and explicit Start.

A reproducible [two-arm cardboard-box example](examples/box-lift/BOX_DEMO.md)
uses FsIK endpoint/local IK, FsMotion approach/return routes, and one shared clock
for all 14 arm joints. Its stages are approach, simulated grasp, synchronized
10 cm lift, lower, withdraw and return. Every lift waypoint preserves both hand
orientations and their separation. The JSON contains the complete 120 Hz replay;
a robot-local executor would be needed to run it on hardware.

This is a kinematic demonstration, not a physically validated lifting task.
The simulation-specific collision profile retains cross-arm checks but excludes
selected mount/same-arm pairs and calibrates torso clearance at home. The box and
support are visual objects, not collision obstacles. Grip, payload, contact,
gravity and torque limits are not modeled. No physical robot is connected.

Axol has native SDK motion control and LeRobot recording/replay, but our inspected
SDK does not provide a ROS JointTrajectory/FollowJointTrajectory receiver. Future
trajectory contracts can follow those conventions with an Axol SDK adapter;
LeRobot is useful for recording demonstrations and learning camera-guided actions.

Fine-tuned policy with mandatory simulator review: [workflow and setup](docs/POLICY_PREVIEW.md).

Two reusable [default ready poses](docs/DEFAULT_POSES.md) are available in Tasks and Manual controls: **VR ready** with slightly bent elbows and **Table ready** with both grippers one inch above the recorded operating posture. Each uses a freshly reviewed route that prioritizes minimal forward sweep and permits sideways clearance.

### Focused pose controls

Open **Set pose** from Tasks or Manual controls. **Poses** offers VR ready and Table ready;
**Position robot** guides front carry, driving, parking, and table readiness. **Advanced**
contains joint controls, Cosmos requests, and diagnostics. Configure the Cosmos endpoint and model under **Settings → Cosmos**. The panel shows only the
current step, with technical information under Details. Review bounds and explicit
Enable hold / Plan / Start actions remain separate. Back preserves task drafts and active
workflow state. See [Default ready poses](docs/DEFAULT_POSES.md).


Model-led arm tasks can run without manually entering a table footprint: clear
**Check measured table geometry for tasks** in Tasks or Setup, then confirm
supervision and use the existing Prepare / Start controls. The UI marks table
collision checking as off; robot-local checks and the configured remote authority deadline
remain. Preparation pose routes and their table/frame bindings remain checked.
See [task workspace details](docs/TASK_WORKSPACE.md#model-led-task-environment).

See [continuous inference and trajectory stitching](docs/CONTINUOUS_INFERENCE.md) for the asynchronous task pipeline and its validation.

Gripper clearance uses the complete SDK gripper/finger surfaces, including every jaw opening. See [Gripper surface clearance](docs/OPERATOR_CONTROLS.md#gripper-surface-clearance) for the tabletop estimate, 10 mm margin, bounded task correction and supervised recovery behavior.

### Log
```
Set-Location "$env:LOCALAPPDATA\Axol.Controller\diagnostics"
Get-Content -LiteralPath .\desktop.jsonl -Tail 50 -Wait
```
### Real Time Chunking (RTC)
https://www.pi.website/research/real_time_chunking

Native Windows LiveKit H.265 receive support and reproducible DLL builds: [LIVEKIT_H265.md](docs/LIVEKIT_H265.md).
