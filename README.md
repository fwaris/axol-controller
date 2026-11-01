# Axol controller

F#/.NET 10 Windows desktop task workspace for Axol, built with Avalonia.FuncUI/Elmish. Chat-style task cards support reviewed inference, continuous execution, local visual completion and persistent Freeze / saved-pose Return controls. See [Task workspace](docs/TASK_WORKSPACE.md) for setup and operation.

```text
Avalonia keyboard/UI -> F# runtime -> loopback SSH forward over Tailscale
                                       -> Python adapter on Axol -> Jelly SDK -> Rust/CAN
```

## Build and run

The active checkout is `D:\s\ChatGPT\axol setup`, outside OneDrive. Recovered Git history and uncommitted task-workspace changes are preserved here. Open this folder for future development. Credentials, settings and saved poses continue to use Windows Credential Manager and LocalAppData.

Use the **Connection mode** switch while disconnected: **Real Axol** connects over SSH with your saved settings; **Simulation** starts local test processes and shows moving green squares as camera test images. Changing modes clears previous telemetry and arm proposals. It does not connect or enable motors; press **Connect**, then explicitly arm or enable joints as needed. Disconnect before switching modes.

Local simulation requires `.venv/Scripts/python.exe` with `robot/requirements-simulator.txt` installed, or an interpreter supplied through `AXOL_SIMULATOR_PYTHON`. The existing `-Simulation` launcher remains supported.

With `AXOL_MODE=simulation` and no `AXOL_ENDPOINT`, Connect starts and owns the local base, arm and camera simulator services. Supply `AXOL_ENDPOINT` only when connecting to an already running external simulator.

Requires the .NET 10 SDK (`global.json` pins 10.0.401, allowing newer patches) and Tailscale. The Windows app uses SSH.NET; no terminal or local Python is required for a normal robot connection. Windows OpenSSH is used only for manual recovery.

```powershell
cd 'D:\s\ChatGPT\axol setup'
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

Normal control replies have a one-second transport timeout so camera/arm startup and Tailscale jitter do not immediately drop the session. This does not extend movement authority: manual wheels stop/disarm after 500 ms without fresh input (navigation retains 150 ms). A bounded sender keeps fresh inputs flowing independently of reply latency. Shutdown sends the arm service one termination request and waits for verified cleanup; a failed arm exit or remaining core still blocks service restoration.

## Driving

Connecting enables no motors. Release all keys and click **Arm** to enable stationary wheels. Hold **Shift**, then use **W/S** for forward/backward, **A/D** for left/right strafe, and **Q/E** for counterclockwise/clockwise turning. Opposite directions cancel; diagonals retain the translation limit.

Release movement keys to request zero. **Space** or **Stop / Disarm** revokes movement authority. Window deactivation, minimization, text entry, stale UI input, and lost connections stop/disarm. Reconnect does not resume motion. Explicit rearming is required.

Initial settings: wheel max 5 rad/s, translation magnitude <=0.2 normalized, yaw <=0.2 normalized, turn scale 0.5. Existing parking gains and slew are retained; axis snap and yaw hold are disabled for first calibration. Lift is disabled; arm control requires a separate explicit Enable Arms action. Requests are **normalized demands**, not m/s or rad/s body motion, odometry, or verified position. The displayed parking/fault flags are SDK reports.

The UI captures input every 20 ms. The F# worker sends only fresh captures (100 ms maximum age), keeps at most 32 requests in flight with expiring input deadlines, and disconnects after a one-second non-arm response timeout. The adapter independently expires manual wheel motion after 500 ms (navigation after 150 ms), checks expiry before renewing, and invalidates old arm epochs. Its loop runs at 50 Hz, with SDK command timeout 200 ms and CAN timeout 200 ms. Zero commands use the configured slew; these timeouts are not a guaranteed physical stopping distance. Stop/disarm retains parking hold; adapter shutdown disables wheels.

## Camera previews

Visual base/arm telemetry is sampled together at 10 Hz while keyboard and movement authority captures continue every 20 ms. Arm inputs keep stable control identities as telemetry, faults, and plans appear or disappear. Settings edits use individual typed Elmish messages; rendering a different field cannot replay a callback with an old settings record. Repeated Stop requests retain arm holding torque and invalidate movement plans. SDK startup refusals preserve the robot's reported error. Read-only telemetry shows measured joint angles and model-limit warnings without granting authority. Enable/Hold allows measured positions up to 0.2° beyond a model limit, with a fresh pose check immediately before SDK enable. This application allowance covers the observed −0.030° elbow reading; it is not a manufacturer-specified tolerance. Planning also accepts this bounded encoder allowance for the measured start and captured saved poses, projecting boundary readings to the nearest legal angle and listing each adjustment for review. All generated starts, targets, and trajectories retain the model limits; explicit Start is still required. SDK target clamping and latched faults remain in force; enabling may make a small correction at the limit.

Connect automatically opens previews for **Head / downward stereo**, **Left wrist**, and **Right wrist**, using the serial assignments and streaming preferences already saved on Axol. No VR session is needed. Cameras do not arm wheels. The head preview shows one stereo eye (left by default, or right if selected in Axol's settings); depth and model inference are not started.

Previews are JPEG, capped at 480 pixels wide and 5 frames per second per camera. Status shows opening, live, disabled, unassigned, stale, or a camera fault. Images clear after about 900 ms without a fresh received frame. These previews support supervised manual driving; they do not provide autonomous navigation.

SSH handshakes and camera warmup finish before the control connection starts. Video uses its own SSH connection and loopback WebSocket on the control port plus one: normally Windows `127.0.0.1:8767` forwards to Axol `127.0.0.1:8767`. Wheels remain on 8766, arms on 8768 through a third SSH connection. Endpoints stay private to loopback with camera/arm session tokens. Reserve all three ports; ports above 65533 cannot provide the full arm session.

Each physical camera captures in a separate process using the installed SDK, and the video server retains only its latest frame. The F# client uses a bounded request pipeline, coalesces frames per camera, and decodes outside the UI thread. Camera status uses DU states and Elmish messages; image presentation bypasses Elmish. Camera failure leaves the motion runtime independent. Disconnect stops the camera workers before restoring Axol's previous service. The ZED daemon and SDK installation are untouched.

An independent decoder continuously samples the latest-frame cache, with one pending decoded pixel buffer per camera. It keeps running while the UI is busy, reuses pooled working buffers, and never posts individual frames to the UI dispatcher or Elmish. The UI first presents the newest decoded pixels in one reusable `WriteableBitmap` per camera, then evaluates freshness; it invalidates painting only. `Image.Source` stays unchanged between frames of the same size. Only camera health changes enter Elmish. Cameras and the motion canvas retain their visual parents when resizing or switching compact views; those changes alter visibility and layout. Regression checks verify changing pixels with stable sources during resizing, view switching, and an intentional UI stall longer than the stale-image timeout.

The video client keeps at most three requests in flight, replenishing one after each reply. This shares network latency across the camera feeds without accumulating an unbounded frame queue. The latest-frame cache and decode stage remain bounded; stale images are still cleared at the existing freshness limit. Older camera adapters remain compatible with the unchanged version-one protocol.

Real Axol validation on 2026-10-29 recorded 1,314 displayed frames across the three feeds in 90 seconds (about 4.9 fps per camera), with no blank transitions, image-source replacements or visual detachments. Before the transport/presentation correction, the same setup recorded 90 frame updates and 76 blank transitions in 30 seconds. Local regression checks also pause the UI for 1.1 seconds while capture/decoding continues, then verify fresh pixels appear without blanking. These measurements retain the configured 5 fps limit and existing freshness checks.

Hardware check on the installed SDK 0.2.16: all three configured cameras produced fresh 480×300 JPEGs through the SSH video connection during a 20-second sustained check with wheels disabled; disconnect restored the prior service. Automated tests cover camera authentication, competing viewers, reconnect generations, bounded packets/latest frames, rendered images, and clearing images on video loss. Motion direction and stopping-distance acceptance still require supervised hardware trials.

## Development simulation and tests

FsIK hand translations now use package `0.1.0-local.7` with continuous timing.
The **FsIK extra geometry audit** checkbox defaults on and can be changed only
while holding or disconnected. Turning it off skips the additional 0.1 mm /
0.1 degree per-sample audit. Required protocol, model/start identity, finite
values, joint limits, other-arm immobility, velocity, acceleration, tip speed,
general 5 mm / 5 degree path checks and collision checks remain enforced.
This option never enables arms or starts a plan.

One numerical worker and its .NET child are reused serially within an arm
connection, caching only immutable model chains and SDK compilation resources.
Targets and trajectories are not cached. Replies must match a unique request ID
and the current arm epoch. Cancellation, timeout, malformed replies and disconnect
discard the worker; reconnect reads measured joints and never resumes old motion.
The same controls apply to real and simulated sessions; physical commissioning
of the new continuous trajectories remains an operator task.

The desktop Simulation session sends measured arm joints over a one-way,
nonblocking loopback UDP feed on port 8003. Start the read-only 3D viewer with
`dotnet fsi scripts/Start-SimulationViewer.fsx` and open `http://127.0.0.1:8002`.
The launcher accepts `--python` for an environment containing `viser` and
`yourdfpy`, and `--urdf` for the official Axol URDF with its mesh assets.
Its defaults use the existing simulator environment/assets under
`temp/mathnet-ik/Simulation`. The viewer follows measured joints from both SDK
and FsIK plans only after explicit Start; it cannot send motor commands.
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
dotnet fantomas src tests --check
```

Client integration tests start isolated simulators and an SSH test server on ephemeral loopback ports. Set `AXOL_TEST_PYTHON` to use another interpreter with the test dependencies installed. These fixtures never import the Axol SDK or access hardware. The simulator launcher explicitly selects SIMULATION mode, displayed before Connect.

Run both Debug and Release suites: VS Code Solution Explorer uses Debug by default, and its connection handshakes must work with unoptimized F# task continuations as well as Release code.

## Hardware acceptance and later work

Hardware validation is required on the installed robot before relying on motion behavior: confirm settings/CAN mapping, wheel signs with short low-speed forward/strafe/turn trials, parking, key release, Stop, focus loss, SSH loss, adapter/process termination, and measured stopping distances. Use a clear level area with secured arms and a human operator. Initial development and automated tests do not constitute a hardware validation.

Cosmos3 Edge can now propose bounded arm pose actions. See [the arm operator guide](docs/ARM_CONTROLLER.md) for Enable Arms, measured-pose capture, Cosmos settings, plan review, and explicit Start. Stop retains arm holding torque; wheel driving is locked while arm mode is active. Supervised navigation hold is documented in [COSMOS_NAVIGATION.md](docs/COSMOS_NAVIGATION.md). Autonomous navigation and object-aware lifting remain future work.

## Layout

- `src/Axol.Client`: immutable input/domain model, versioned protocol, transport runtime, DU/message-driven connection lifecycle, SSH transport and credential boundary.
- `src/Axol.Controller`: pure Elmish model/update, effect interpreter, Settings UI, keyboard/focus handling, desktop lifecycle.
- `robot`: Linux SDK adapter, service/session supervisor, simulator, adapter tests.
- `scripts`: manual launcher.
- `tests`: domain, UI-policy, and F#-to-Python integration tests.

SDK behavior was inspected against [Almond's public Axol source](https://github.com/almond-bot/axol) at revision `823cc3b5a6f0e64c733ecf815e8178c917c389ae` and the [Axol documentation](https://docs.almond.bot/). The installed robot is checked separately at startup.


## FsIK package

IK geometry, bounded solving and trajectory timing are maintained in the standalone `D:\s\repos\FsIK` repository. The controller's `Axol.MathNetPlanner` process, Kinematics integration tests and benchmarks consume the local `FsIK` NuGet package. Its namespace is `FsIK`. The library derives from the allocation campaign champion and exposes immutable records, DUs and lists. The pinned `0.1.0-local.7` package includes double-precision geometry and reusable solver/trajectory scratch, plus bounded local IK for hand translations. Each accepted waypoint limits absolute joint change to 0.1 rad; failed local intervals are subdivided without global restart seeds. Exhausted limits reject the complete plan. See `D:\s\repos\FsIK\docs\PATH_CONTINUITY_RESULTS.md` for correctness, allocation and timing results.

The pinned `FsIKPackageVersion` is in `Directory.Packages.props`. `NuGet.Config` maps only FsIK to `../../repos/FsIK/artifacts/packages` (the existing `D:\s\repos\FsIK` checkout); other dependencies use nuget.org. Build the local package before restoring the controller on a fresh machine:

```text
dotnet fsi D:\s\repos\FsIK\scripts\Build.fsx pack
dotnet test Axol.slnx -c Release
```

For subsequent solver changes, bump `FsIKVersion` in the library, build and validate the new package, then update the controller's pinned `FsIKPackageVersion`. The Linux ARM64 planner bundle depends on the pinned package DLL and is rebuilt when that version changes. Package validation uses the frozen 1,100 known-reachable target corpus and independent NumPy oracle; see the FsIK README. `src/Axol.Kinematics` is no longer a controller source project. Robot JSON protocol, model identity, plan review and explicit Start remain controller responsibilities.


## Offline collision planning and coordinated box demo

The sibling [FsIK repository](https://github.com/fwaris/FsIK) contains the standalone
FsMotion collision-planning component (`0.1.0-local.2`). It plans bounded joint-space
routes with conservative capsule collision checks and fail-closed swept-edge
validation. It is separate from IK and is not integrated into hardware execution.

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
